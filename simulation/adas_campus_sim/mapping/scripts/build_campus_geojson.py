"""Build the campus GIS layers (GeoJSON per layer + one GeoPackage) from the evidence that exists.

Inputs, each reviewed by hand:
* ``config/osm_selection.yaml`` - which OpenStreetMap elements become campus features (ODbL snapshot);
* ``source_data/gps_control_points.csv`` - transcribed GPS camera positions;
* ``source_data/survey/*.geojson`` - surveyed or otherwise verified features, if any exist.

Nothing is drawn by hand here and nothing is traced from the Google Maps screenshot. A layer is written
only if it has at least one feature; layers without evidence (for example campus roads) are listed as
missing in the build summary.

    python -m mapping.scripts.build_campus_geojson
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import yaml
from shapely.geometry import LineString, Polygon

from mapping.scripts import gis_schema as S
from mapping.scripts.extract_gps_evidence import CSV_PATH, read_points
from mapping.scripts.transform_coordinates import MAPPING_DIR, load_frame, to_enu

SELECTION = MAPPING_DIR / "config" / "osm_selection.yaml"
SURVEY_DIR = MAPPING_DIR / "source_data" / "survey"
OSM_LICENCE = "Map data (c) OpenStreetMap contributors, ODbL 1.0 (https://opendatacommons.org/licenses/odbl/1-0/)"
FIXED_GPKG_DATE = "2026-11-29T00:00:00Z"  # keeps the GeoPackage byte-stable between rebuilds


def _rel(p: Path) -> str:
    return str(p.relative_to(MAPPING_DIR.parent))


def load_osm(snapshot: Path) -> tuple[dict, dict, dict]:
    snap = json.loads(snapshot.read_text())
    nodes = {e["id"]: (e["lon"], e["lat"]) for e in snap["elements"] if e["type"] == "node"}
    ways = {e["id"]: e for e in snap["elements"] if e["type"] == "way"}
    return snap, nodes, ways


def osm_features(selection: dict, snapshot_path: Path) -> tuple[dict[str, list[dict]], dict]:
    snap, nodes, ways = load_osm(snapshot_path)
    frame = load_frame()
    layers: dict[str, list[dict]] = {}
    info: dict = {"selected": [], "osm_roads_inside_boundary": []}
    boundary_enu = None
    for sel in selection["features"]:
        kind, oid = sel["osm"].split("/")
        if kind != "way":
            raise ValueError(f"only OSM ways are supported, got {sel['osm']}")
        w = ways[int(oid)]
        ring = [nodes[n] for n in w["nodes"]]
        if ring[0] != ring[-1]:
            raise ValueError(f"{sel['osm']} is not closed")
        layer = sel["layer"]
        if "Polygon" not in S.LAYERS[layer]:
            raise ValueError(f"layer {layer} does not take polygons")
        props = {
            "feature_id": f"OSM-W{oid}",
            "feature_type": sel["feature_type"],
            "name": sel["name"],
            "geometry_source": f"OpenStreetMap way {oid} version {w['version']} ({w['timestamp']})",
            "source_file": _rel(snapshot_path),
            "confidence": sel["confidence"],
            "verification_status": "UNVERIFIED (no survey or independent source)",
            "measured_or_estimated": "ESTIMATED",
            "notes": " ".join(sel["notes"].split()),
            "osm_tags": json.dumps(w.get("tags", {}), sort_keys=True, ensure_ascii=False),
        }
        layers.setdefault(layer, []).append(
            {
                "type": "Feature",
                "properties": props,
                "geometry": {"type": "Polygon", "coordinates": S.round_coords([ring])},
            }
        )
        info["selected"].append(sel["osm"])
        if layer == "campus_boundary":
            boundary_enu = Polygon([to_enu(frame, *p) for p in ring])

    if boundary_enu is not None:
        buf = boundary_enu.buffer(float(selection["context_roads"]["buffer_m"]))
        interior = boundary_enu.buffer(-5.0)
        for wid, w in sorted(ways.items()):
            t = w.get("tags", {})
            if "highway" not in t or any(n not in nodes for n in w["nodes"]):
                continue
            line = LineString([to_enu(frame, *nodes[n]) for n in w["nodes"]])
            if not line.intersects(buf):
                continue
            inside = line.intersection(interior).length
            if inside > 1.0:
                info["osm_roads_inside_boundary"].append(
                    {"way": wid, "highway": t["highway"], "length_inside_m": round(inside, 1)}
                )
            name = t.get("name") or f"OSM {t['highway']} road"
            props = {
                "feature_id": f"OSM-W{wid}",
                "feature_type": "context_road",
                "name": name,
                "geometry_source": f"OpenStreetMap way {wid} version {w['version']} ({w['timestamp']})",
                "source_file": _rel(snapshot_path),
                "confidence": "ESTIMATED",
                "verification_status": "UNVERIFIED (no survey or independent source)",
                "measured_or_estimated": "ESTIMATED",
                "notes": (
                    "Context only: a public or neighbouring road near the campus, not a cart route. No width in OSM."
                ),
                "highway": t["highway"],
                "access": t.get("access", ""),
                "osm_source_tag": t.get("source", ""),
            }
            layers.setdefault("context_roads", []).append(
                {
                    "type": "Feature",
                    "properties": props,
                    "geometry": {
                        "type": "LineString",
                        "coordinates": S.round_coords([list(nodes[n]) for n in w["nodes"]]),
                    },
                }
            )
    info["osm_snapshot_retrieved"] = snap.get("retrieved")
    return layers, info


def gps_features(csv_path: Path) -> list[dict]:
    feats = []
    for r in read_points(csv_path):
        if r["latitude"] == "UNKNOWN":
            continue
        acc = r["horizontal_accuracy_m"]
        props = {
            "feature_id": r["point_id"],
            "feature_type": "gps_camera_position",
            "name": f"{r['point_id']} {r['photo_id']}",
            "geometry_source": f"{r['gps_source']}, printed on the photograph, transcribed by eye",
            "source_file": _rel(csv_path),
            "confidence": "ESTIMATED",
            "verification_status": r["verification_status"],
            "measured_or_estimated": "MEASURED",
            "notes": (
                f"Camera position, not a feature. Stated accuracy {acc} m. "
                if acc
                else "Camera position, not a feature. No accuracy printed. "
            )
            + r["notes"],
            "coordinate_type": r["coordinate_type"],
            "capture_date": r["capture_date"],
            "capture_time": r["capture_time"],
            "horizontal_accuracy_m": float(acc) if acc else None,
            "duplicate_status": r["duplicate_status"],
            "position_fix_group": r["position_fix_group"],
            "visible_landmark": r["visible_landmark"],
        }
        feats.append(
            {
                "type": "Feature",
                "properties": props,
                "geometry": {"type": "Point", "coordinates": [float(r["longitude"]), float(r["latitude"])]},
            }
        )
    return feats


def survey_features(survey_dir: Path) -> dict[str, list[dict]]:
    """Verified features supplied as GeoJSON, one file per layer (survey/<layer>.geojson)."""
    out: dict[str, list[dict]] = {}
    if not survey_dir.is_dir():
        return out
    for p in sorted(survey_dir.glob("*.geojson")):
        if p.stem not in S.LAYERS:
            raise ValueError(f"{p.name}: unknown layer {p.stem!r}")
        out[p.stem] = json.loads(p.read_text())["features"]
    return out


def write_gpkg(paths: dict[str, Path], gpkg: Path) -> bool:
    if shutil.which("ogr2ogr") is None:
        print("ogr2ogr not found: GeoPackage not rebuilt", file=sys.stderr)
        return False
    gpkg.unlink(missing_ok=True)
    env = dict(os.environ, OGR_CURRENT_DATE=FIXED_GPKG_DATE)
    for i, (layer, p) in enumerate(sorted(paths.items())):
        cmd = ["ogr2ogr", "-f", "GPKG", str(gpkg), str(p), "-nln", layer, "-a_srs", "EPSG:4326"]
        if i:
            cmd.insert(1, "-update")
        subprocess.run(cmd, check=True, env=env)
    return True


def build(
    gis_dir: Path = S.GIS_DIR,
    csv_path: Path = CSV_PATH,
    selection_path: Path = SELECTION,
    survey_dir: Path = SURVEY_DIR,
    gpkg: bool = True,
) -> dict:
    selection = yaml.safe_load(selection_path.read_text())
    snapshot = MAPPING_DIR / selection["snapshot"]
    layers, info = osm_features(selection, snapshot)
    layers["gps_camera_positions"] = gps_features(csv_path)
    for layer, feats in survey_features(survey_dir).items():
        layers.setdefault(layer, []).extend(feats)

    for old in gis_dir.glob("*.geojson"):  # stale layers must not survive a rebuild
        old.unlink()
    written = {}
    for layer, feats in layers.items():
        osm_based = any(f["properties"]["geometry_source"].startswith("OpenStreetMap") for f in feats)
        meta = {
            "crs": "EPSG:4326",
            "generator": "mapping/scripts/build_campus_geojson.py",
            "local_frame": "mapping/config/local_frame.yaml",
        }
        if osm_based:
            meta["licence"] = OSM_LICENCE
        written[layer] = S.write_layer(layer, feats, meta, gis_dir)
    gpkg_ok = write_gpkg(written, gis_dir / S.GPKG_NAME) if gpkg else False
    summary = {
        "layers": {k: len(v) for k, v in sorted(layers.items())},
        "missing_layers": [k for k in S.LAYERS if k not in layers],
        "geopackage": S.GPKG_NAME if gpkg_ok else None,
        **info,
    }
    (gis_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gis-dir", type=Path, default=S.GIS_DIR)
    ap.add_argument("--no-gpkg", action="store_true", help="skip the GeoPackage (no GDAL available)")
    a = ap.parse_args(argv)
    print(json.dumps(build(a.gis_dir, gpkg=not a.no_gpkg), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
