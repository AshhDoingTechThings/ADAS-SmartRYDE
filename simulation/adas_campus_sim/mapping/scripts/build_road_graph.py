"""Build the campus road graph and check it against the real vehicle dimensions.

Input: the ``roads`` GIS layer (LineString centrelines with a measured ``width_m``). Lines are noded at
every intersection, junctions become graph nodes, and each edge is checked for:

* corridor width vs. the cart: body width + 2 x footprint padding from config/vehicle_dimensions.yaml;
* curvature (three-point circumradius at interior vertices) vs. planner_min_turning_radius;
* connectivity (components) and dead ends.

If the ``roads`` layer does not exist, nothing is built: the script exits with status 2 and says why.
It never invents a road, a width or a junction.

    python -m mapping.scripts.build_road_graph
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import networkx as nx
import shapely
import yaml
from shapely.geometry import LineString
from shapely.ops import unary_union

from mapping.scripts import gis_schema as S
from mapping.scripts.transform_coordinates import MAPPING_DIR, LocalFrame, from_enu, load_frame, to_enu

VEHICLE_YAML = MAPPING_DIR.parent / "config" / "vehicle_dimensions.yaml"
GRAPH_DIR = MAPPING_DIR / "graph"
NODE_SNAP_M = 0.05


class NoRoadData(RuntimeError):
    pass


def vehicle_limits(path: Path = VEHICLE_YAML) -> dict:
    v = yaml.safe_load(path.read_text())["vehicle"]
    return {
        "body_width_m": float(v["body_width"]),
        "footprint_padding_m": float(v["footprint_padding"]),
        "required_corridor_width_m": float(v["body_width"]) + 2.0 * float(v["footprint_padding"]),
        "min_turning_radius_m": float(v["planner_min_turning_radius"]),
        "vehicle_dimensions_provisional": bool(v.get("provisional", True)),
    }


def circumradius(a, b, c) -> float:
    ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
    area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
    return math.inf if area2 < 1e-12 else ab * bc * ca / (2.0 * area2)


def _key(p) -> tuple[float, float]:
    return (round(p[0] / NODE_SNAP_M) * NODE_SNAP_M, round(p[1] / NODE_SNAP_M) * NODE_SNAP_M)


def build_graph(roads: dict, frame: LocalFrame, limits: dict) -> tuple[nx.Graph, dict]:
    src = []
    for f in roads["features"]:
        p = f["properties"]
        if f["geometry"]["type"] != "LineString":
            raise ValueError(f"{p['feature_id']}: roads must be LineString centrelines")
        w = p.get("width_m")
        if w is None or not isinstance(w, (int, float)) or w <= 0:
            raise ValueError(f"{p['feature_id']}: width_m missing or invalid; widths are never assumed")
        line = LineString([to_enu(frame, lon, lat) for lon, lat, *_ in f["geometry"]["coordinates"]])
        line = shapely.set_precision(line, 0.01)  # 1 cm grid so shared junction points node exactly
        src.append((line, p))
    noded = unary_union([s[0] for s in src])
    segments = list(getattr(noded, "geoms", [noded]))
    g = nx.Graph()
    for seg in segments:
        # Attribute each noded segment to the source centreline it lies on.
        mid = seg.interpolate(0.5, normalized=True)
        line, p = min(src, key=lambda s: s[0].distance(mid))
        coords = list(seg.coords)
        a, b = _key(coords[0]), _key(coords[-1])
        if a == b and seg.length < 2 * NODE_SNAP_M:
            continue  # degenerate sliver from noding
        radii = [circumradius(*coords[i - 1 : i + 2]) for i in range(1, len(coords) - 1)]
        for n in (a, b):
            g.add_node(n, x=n[0], y=n[1])
        g.add_edge(
            a,
            b,
            length_m=seg.length,
            width_m=float(p["width_m"]),
            feature_id=p["feature_id"],
            confidence=p["confidence"],
            min_radius_m=min(radii) if radii else math.inf,
            coords=coords,
        )
    issues = []
    for _a, _b, d in g.edges(data=True):
        if d["width_m"] < limits["required_corridor_width_m"]:
            issues.append(
                {
                    "type": "TOO_NARROW",
                    "feature_id": d["feature_id"],
                    "width_m": d["width_m"],
                    "required_m": limits["required_corridor_width_m"],
                }
            )
        if d["min_radius_m"] < limits["min_turning_radius_m"]:
            issues.append(
                {
                    "type": "SHARP_BEND",
                    "feature_id": d["feature_id"],
                    "radius_m": round(d["min_radius_m"], 2),
                    "required_m": limits["min_turning_radius_m"],
                }
            )
    comps = list(nx.connected_components(g))
    if len(comps) > 1:
        issues.append({"type": "DISCONNECTED", "components": len(comps)})
    dead_ends = [n for n in g.nodes if g.degree(n) == 1]
    summary = {
        "vehicle": limits,
        "nodes": g.number_of_nodes(),
        "edges": g.number_of_edges(),
        "junctions": sum(1 for n in g.nodes if g.degree(n) >= 3),
        "dead_ends": len(dead_ends),
        "components": len(comps),
        "total_length_m": round(sum(d["length_m"] for *_, d in g.edges(data=True)), 2),
        "confidence_of_edges": sorted({d["confidence"] for *_, d in g.edges(data=True)}),
        "issues": issues,
    }
    return g, summary


def graph_geojson(g: nx.Graph, frame: LocalFrame) -> dict:
    feats = []
    ids = {n: i for i, n in enumerate(sorted(g.nodes))}
    for n in sorted(g.nodes):
        feats.append(
            {
                "type": "Feature",
                "geometry": {"type": "Point", "coordinates": S.round_coords(list(from_enu(frame, *n)))},
                "properties": {
                    "element": "node",
                    "node_id": ids[n],
                    "degree": g.degree(n),
                    "x_m": round(n[0], 2),
                    "y_m": round(n[1], 2),
                },
            }
        )
    for a, b, d in sorted(g.edges(data=True), key=lambda e: (ids[e[0]], ids[e[1]])):
        feats.append(
            {
                "type": "Feature",
                "geometry": {
                    "type": "LineString",
                    "coordinates": S.round_coords([list(from_enu(frame, *c)) for c in d["coords"]]),
                },
                "properties": {
                    "element": "edge",
                    "from": ids[a],
                    "to": ids[b],
                    "length_m": round(d["length_m"], 2),
                    "width_m": d["width_m"],
                    "feature_id": d["feature_id"],
                    "confidence": d["confidence"],
                    "min_radius_m": None if math.isinf(d["min_radius_m"]) else round(d["min_radius_m"], 2),
                },
            }
        )
    return {"type": "FeatureCollection", "name": "road_graph", "metadata": {"crs": "EPSG:4326"}, "features": feats}


def run(gis_dir: Path = S.GIS_DIR, out_dir: Path = GRAPH_DIR, vehicle_yaml: Path = VEHICLE_YAML) -> dict:
    roads = S.read_layer("roads", gis_dir)
    if roads is None:
        raise NoRoadData("no 'roads' layer: there are no verified campus road centrelines, so no graph is built")
    frame = load_frame()
    g, summary = build_graph(roads, frame, vehicle_limits(vehicle_yaml))
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "road_graph.geojson").write_text(json.dumps(graph_geojson(g, frame), indent=1) + "\n")
    (out_dir / "road_graph_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gis-dir", type=Path, default=S.GIS_DIR)
    ap.add_argument("--out", type=Path, default=GRAPH_DIR)
    a = ap.parse_args(argv)
    try:
        s = run(a.gis_dir, a.out)
    except NoRoadData as e:
        print(f"NOT BUILT: {e}", file=sys.stderr)
        return 2
    print(json.dumps(s, indent=2))
    return 1 if s["issues"] else 0


if __name__ == "__main__":
    sys.exit(main())
