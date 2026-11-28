"""Validate the campus GIS layers and derive the map's acceptance status from the data.

Checks: layer names and geometry types, required attributes and enums, unique feature ids, valid
geometry, plausible coordinates, CRS and licence metadata, evidence behind every VERIFIED_* claim,
GPS camera positions against the campus boundary, GeoPackage vs. GeoJSON consistency (read with
sqlite3, so no GDAL is needed), and - when campus roads exist - the road graph against the vehicle.

The status is computed, never typed in:

    VISUAL REFERENCE ONLY                         no drivable geometry
    GEOREFERENCED PRELIMINARY MAP                 drivable geometry exists, none of it verified
    METRIC CAMPUS MAP WITH PARTIAL VERIFICATION   some drivable geometry verified (survey/GPS/visual)
    SURVEY-VERIFIED CAMPUS MAP                    every drivable feature VERIFIED_SURVEY

    python -m mapping.scripts.validate_gis_map
"""

from __future__ import annotations

import argparse
import json
import sqlite3
import sys
from pathlib import Path

from shapely.geometry import Point, Polygon, shape

from mapping.scripts import gis_schema as S
from mapping.scripts.transform_coordinates import MAPPING_DIR, load_frame, to_enu

LAT_RANGE = (17.0, 17.8)
LON_RANGE = (78.0, 78.8)


def _coords(geom: dict):
    c = geom["coordinates"]
    if geom["type"] == "Point":
        return [c]
    if geom["type"] == "LineString":
        return c
    return [p for ring in c for p in ring]


def check_layers(gis_dir: Path) -> tuple[dict[str, dict], list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    layers: dict[str, dict] = {}
    ids: set[str] = set()
    for p in sorted(gis_dir.glob("*.geojson")):
        layer = p.stem
        if layer not in S.LAYERS:
            errors.append(f"{p.name}: unknown layer")
            continue
        fc = json.loads(p.read_text())
        layers[layer] = fc
        meta = fc.get("metadata", {})
        if meta.get("crs") != "EPSG:4326":
            errors.append(f"{layer}: metadata.crs must be EPSG:4326")
        if not fc.get("features"):
            errors.append(f"{layer}: empty layer file (placeholders are not allowed)")
        for f in fc.get("features", []):
            pr = f.get("properties", {})
            fid = pr.get("feature_id", "?")
            where = f"{layer}/{fid}"
            for k in S.REQUIRED_ATTRIBUTES:
                if k not in pr or pr[k] is None or (k != "notes" and str(pr[k]).strip() == ""):
                    errors.append(f"{where}: missing attribute {k}")
            if fid in ids:
                errors.append(f"{where}: duplicate feature_id")
            ids.add(fid)
            if pr.get("confidence") not in S.CONFIDENCE:
                errors.append(f"{where}: confidence {pr.get('confidence')!r} not in {S.CONFIDENCE}")
            if pr.get("measured_or_estimated") not in S.MEASURED_OR_ESTIMATED:
                errors.append(f"{where}: measured_or_estimated {pr.get('measured_or_estimated')!r} invalid")
            if str(pr.get("confidence", "")).startswith("VERIFIED") and not pr.get("verification_reference"):
                errors.append(f"{where}: {pr['confidence']} claimed without a verification_reference")
            if pr.get("confidence") == "VERIFIED_SURVEY" and pr.get("measured_or_estimated") != "MEASURED":
                errors.append(f"{where}: VERIFIED_SURVEY must be MEASURED")
            g = f.get("geometry")
            if not g or g.get("type") not in S.LAYERS[layer]:
                errors.append(f"{where}: geometry type {g and g.get('type')} not allowed in {layer}")
                continue
            if not shape(g).is_valid:
                errors.append(f"{where}: invalid geometry")
            for lon, lat, *_ in _coords(g):
                if not (LAT_RANGE[0] <= lat <= LAT_RANGE[1] and LON_RANGE[0] <= lon <= LON_RANGE[1]):
                    errors.append(f"{where}: coordinate ({lon}, {lat}) implausible (lon/lat swapped?)")
                    break
            if layer == "roads" and not isinstance(pr.get("width_m"), (int, float)):
                errors.append(f"{where}: roads need a numeric width_m")
            if pr.get("geometry_source", "").startswith("OpenStreetMap") and "licence" not in meta:
                errors.append(f"{layer}: OSM-derived features without licence metadata")
            if "google" in str(pr.get("geometry_source", "")).lower():
                errors.append(f"{where}: geometry derived from Google Maps content is not allowed")
    return layers, errors, warnings


def check_gps_in_boundary(layers: dict[str, dict]) -> dict:
    if "campus_boundary" not in layers or "gps_camera_positions" not in layers:
        return {"status": "NOT CHECKED"}
    frame = load_frame()
    poly = shape(layers["campus_boundary"]["features"][0]["geometry"])
    out = {}
    for f in layers["gps_camera_positions"]["features"]:
        pr = f["properties"]
        if pr.get("duplicate_status", "").startswith(("DUPLICATE", "SAME_FIX")):
            continue
        pt = shape(f["geometry"])
        inside = poly.contains(pt)
        # Distance in metres, measured in the local ENU frame.
        ring = Polygon([to_enu(frame, x, y) for x, y in poly.exterior.coords])
        d = ring.exterior.distance(Point(to_enu(frame, pt.x, pt.y)))
        out[pr["feature_id"]] = {"inside": inside, "distance_to_edge_m": round(d, 1)}
    return {"status": "OK", "all_inside": all(v["inside"] for v in out.values()), "per_fix": out}


def check_gpkg(gis_dir: Path, layers: dict[str, dict]) -> dict:
    gpkg = gis_dir / S.GPKG_NAME
    if not gpkg.exists():
        return {"status": "MISSING", "errors": [f"{S.GPKG_NAME} not found"]}
    errors = []
    con = sqlite3.connect(f"file:{gpkg}?mode=ro", uri=True)
    try:
        rows = con.execute("SELECT table_name, data_type, srs_id FROM gpkg_contents").fetchall()
        tables = {r[0]: r for r in rows}
        if set(tables) != set(layers):
            errors.append(f"GeoPackage layers {sorted(tables)} != GeoJSON layers {sorted(layers)}")
        for t, (_, dtype, srs) in tables.items():
            if dtype != "features" or srs != 4326:
                errors.append(f"{t}: data_type {dtype}, srs_id {srs} (expected features, 4326)")
            if t in layers:
                n = con.execute(f'SELECT COUNT(*) FROM "{t}"').fetchone()[0]
                if n != len(layers[t]["features"]):
                    errors.append(f"{t}: {n} rows in GeoPackage vs {len(layers[t]['features'])} in GeoJSON")
                cols = {r[1] for r in con.execute(f'PRAGMA table_info("{t}")')}
                missing = [k for k in S.REQUIRED_ATTRIBUTES if k not in cols]
                if missing:
                    errors.append(f"{t}: GeoPackage columns missing {missing}")
    finally:
        con.close()
    return {"status": "OK" if not errors else "FAIL", "errors": errors}


def map_status(layers: dict[str, dict]) -> tuple[str, str]:
    drivable = [f for layer in S.DRIVABLE_LAYERS for f in layers.get(layer, {}).get("features", [])]
    if not drivable:
        return "VISUAL REFERENCE ONLY", "no drivable geometry (roads / drivable_areas) exists"
    conf = [f["properties"]["confidence"] for f in drivable]
    if all(c == "VERIFIED_SURVEY" for c in conf):
        return "SURVEY-VERIFIED CAMPUS MAP", "every drivable feature is VERIFIED_SURVEY"
    if any(c.startswith("VERIFIED") for c in conf):
        n = sum(c.startswith("VERIFIED") for c in conf)
        return "METRIC CAMPUS MAP WITH PARTIAL VERIFICATION", f"{n} of {len(conf)} drivable features verified"
    return "GEOREFERENCED PRELIMINARY MAP", f"{len(conf)} drivable features, none verified"


def validate(gis_dir: Path = S.GIS_DIR, require_gpkg: bool = True) -> dict:
    layers, errors, warnings = check_layers(gis_dir)
    gps = check_gps_in_boundary(layers)
    if gps.get("status") == "OK" and not gps["all_inside"]:
        warnings.append("some GPS camera positions fall outside the campus boundary")
    gpkg = check_gpkg(gis_dir, layers)
    if require_gpkg:
        errors += gpkg.get("errors", [])
    graph = {"status": "NOT BUILT", "reason": "no roads layer"}
    if "roads" in layers:
        from mapping.scripts.build_road_graph import build_graph, vehicle_limits

        _, summ = build_graph(layers["roads"], load_frame(), vehicle_limits())
        graph = {"status": "BUILT", **summ}
        errors += [f"road graph: {i}" for i in summ["issues"]]
    status, why = map_status(layers)
    return {
        "result": "PASS" if not errors else "FAIL",
        "map_status": status,
        "map_status_reason": why,
        "layers": {k: len(v["features"]) for k, v in layers.items()},
        "missing_layers": [k for k in S.LAYERS if k not in layers],
        "errors": errors,
        "warnings": warnings,
        "gps_vs_boundary": gps,
        "geopackage": gpkg,
        "road_graph": graph,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gis-dir", type=Path, default=S.GIS_DIR)
    ap.add_argument("--out", type=Path, default=MAPPING_DIR / "reports" / "gis_validation.json")
    ap.add_argument("--no-gpkg", action="store_true", help="do not require the GeoPackage")
    a = ap.parse_args(argv)
    r = validate(a.gis_dir, require_gpkg=not a.no_gpkg)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(r, indent=2) + "\n")
    print(
        json.dumps(
            {k: r[k] for k in ("result", "map_status", "map_status_reason", "layers", "errors", "warnings")}, indent=2
        )
    )
    return 0 if r["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
