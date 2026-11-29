"""Export the GIS layers to the simulator's campus-layout format and generate the Nav2 maps from it.

The conversion is direct (same geometry, no editing):

    roads           -> kind "road"           (centreline + width_m)      drivable
    drivable_areas  -> kind "drivable_area"                              drivable
    footpaths       -> kind "footpath"                                   visual only
    buildings       -> kind "building"       (height_m required)         obstacle
    obstacles       -> kind from feature_type (tree / pole / wall / parked_vehicle) obstacle

The layout is then passed to ``scripts/generate_campus.py``, the generator used for the provisional world,
so the occupancy map, the graded keep-out mask and the Gazebo world all come from one geometry.

Refuses (exit status 2) when there is no drivable geometry: an occupancy grid with nothing drivable
would only be a placeholder.

    python -m mapping.scripts.generate_occupancy_grid --out-layout maps/vjit_campus_candidate_layout.geojson \
        --map-dir maps/vjit_candidate_map --world-file worlds/vjit_campus_candidate.sdf
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from mapping.scripts import gis_schema as S
from mapping.scripts.transform_coordinates import MAPPING_DIR, load_frame

WORKSPACE = MAPPING_DIR.parent
OBSTACLE_KINDS = {"tree", "pole", "wall", "parked_vehicle"}


class NoDrivableData(RuntimeError):
    pass


def _kind_props(layer: str, p: dict) -> dict:
    out = {
        "name": p["name"],
        "verified": p["confidence"].startswith("VERIFIED"),
        "source": p["geometry_source"],
        "confidence": p["confidence"],
        "feature_id": p["feature_id"],
    }
    if layer == "roads":
        out.update(kind="road", width=float(p["width_m"]))
    elif layer == "drivable_areas":
        out.update(kind="drivable_area")
    elif layer == "footpaths":
        out.update(kind="footpath")
        if "width_m" in p:
            out["width"] = float(p["width_m"])
    elif layer == "buildings":
        if p.get("height_m") is None:
            raise ValueError(f"{p['feature_id']}: building height_m missing; heights are never assumed")
        out.update(kind="building", height=float(p["height_m"]))
    elif layer == "obstacles":
        if p["feature_type"] not in OBSTACLE_KINDS:
            raise ValueError(f"{p['feature_id']}: obstacle feature_type must be one of {sorted(OBSTACLE_KINDS)}")
        out["kind"] = p["feature_type"]
        for k in ("radius_m", "height_m", "width_m", "length_m", "yaw_rad"):
            if k in p:
                out[k.rsplit("_", 1)[0]] = float(p[k])
    else:
        raise ValueError(layer)
    return out


def export_layout(gis_dir: Path = S.GIS_DIR) -> dict:
    frame = load_frame()
    feats = []
    for layer in ("roads", "drivable_areas", "footpaths", "buildings", "obstacles"):
        fc = S.read_layer(layer, gis_dir)
        for f in (fc or {}).get("features", []):
            feats.append(
                {"type": "Feature", "geometry": f["geometry"], "properties": _kind_props(layer, f["properties"])}
            )
    if not any(f["properties"]["kind"] in ("road", "drivable_area") for f in feats):
        raise NoDrivableData("no roads or drivable_areas layer: nothing drivable to put in an occupancy grid")
    verified = all(f["properties"]["verified"] for f in feats)
    return {
        "type": "FeatureCollection",
        "properties": {
            "title": "VJIT campus CANDIDATE layout (exported from mapping/gis)",
            "warning": "" if verified else "Contains features that are not survey-verified; see mapping/reports.",
            "coordinate_frame": "WGS84",
            "datum": frame.datum,
            "verified": verified,
            "source": "mapping/gis (build_campus_geojson.py)",
        },
        "features": feats,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gis-dir", type=Path, default=S.GIS_DIR)
    ap.add_argument("--out-layout", type=Path, required=True)
    ap.add_argument("--map-dir", type=Path, required=True)
    ap.add_argument("--world-file", type=Path, required=True)
    ap.add_argument("--world-name", default="vjit_campus_candidate")
    a = ap.parse_args(argv)
    try:
        layout = export_layout(a.gis_dir)
    except NoDrivableData as e:
        print(f"NOT GENERATED: {e}", file=sys.stderr)
        return 2
    a.out_layout.parent.mkdir(parents=True, exist_ok=True)
    a.out_layout.write_text(json.dumps(layout, indent=1, sort_keys=True) + "\n")
    sys.path.insert(0, str(WORKSPACE / "scripts"))
    import generate_campus  # the simulator's own generator (maps + keep-out mask + world)

    return generate_campus.main(
        [
            "--layout",
            str(a.out_layout),
            "--map-dir",
            str(a.map_dir),
            "--world-file",
            str(a.world_file),
            "--world-name",
            a.world_name,
        ]
    )


if __name__ == "__main__":
    sys.exit(main())
