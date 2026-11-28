#!/usr/bin/env python3
"""Validate the campus layout, generated maps, waypoints and routes.

Checks
  1. the layout loads and its provisional/verified status is reported;
  2. the generated PGM maps are up to date with the GeoJSON (regenerated in memory and compared);
  3. every waypoint's full vehicle footprint lies on drivable, obstacle-free cells;
  4. every route's start and goal are connected through drivable space that is
     wide enough for the cart (drivable mask eroded by the vehicle half-width);
  5. every road is wider than the vehicle plus a margin.
Writes test_results/map_validation.json; exit code 0 = all checks pass.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "adas_campus_navigation"))
from adas_campus_navigation.campus_geometry import keepout_mask_pixels, load_layout, rasterise, read_pgm  # noqa: E402
from adas_campus_navigation.scenario_metrics import footprint_polygon  # noqa: E402


def erode(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Binary erosion with a disc (numpy only)."""
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > radius_cells * radius_cells:
                continue
            shifted = np.zeros_like(mask)
            ys = slice(max(dy, 0), h + min(dy, 0))
            yd = slice(max(-dy, 0), h + min(-dy, 0))
            xs = slice(max(dx, 0), w + min(dx, 0))
            xd = slice(max(-dx, 0), w + min(-dx, 0))
            shifted[yd, xd] = mask[ys, xs]
            out &= shifted
    return out


def connected(mask: np.ndarray, a: tuple[int, int], b: tuple[int, int]) -> bool:
    if not (mask[a] and mask[b]):
        return False
    seen = np.zeros_like(mask)
    q = deque([a])
    seen[a] = True
    h, w = mask.shape
    while q:
        r, c = q.popleft()
        if (r, c) == b:
            return True
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and mask[nr, nc] and not seen[nr, nc]:
                seen[nr, nc] = True
                q.append((nr, nc))
    return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout", type=Path, default=ROOT / "maps" / "provisional_campus_layout.geojson")
    ap.add_argument("--map-dir", type=Path, default=ROOT / "maps" / "provisional_map")
    ap.add_argument("--waypoints", type=Path, default=ROOT / "config" / "campus_waypoints.yaml")
    ap.add_argument("--vehicle", type=Path, default=ROOT / "config" / "vehicle_dimensions.yaml")
    ap.add_argument("--out", type=Path, default=ROOT / "test_results" / "map_validation.json")
    args = ap.parse_args(argv)

    checks: list[dict] = []

    def check(name: str, ok: bool, detail=None) -> None:
        checks.append({"name": name, "passed": bool(ok), "detail": detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f": {detail}" if detail is not None else ""))

    layout = load_layout(args.layout)
    v = yaml.safe_load(args.vehicle.read_text())["vehicle"]
    provisional = not layout.meta.get("verified", False)
    check("layout_loads", True, f"{len(layout.features)} features, provisional={provisional}")
    if provisional:
        print("       NOTE: layout is PROVISIONAL — NOT AN ACCURATE VJIT MAP")

    map_yaml = yaml.safe_load((args.map_dir / "campus_map.yaml").read_text())
    res = float(map_yaml["resolution"])
    grid, obstacles, drivable = rasterise(layout, res, margin=5.0)
    on_disk_occ = read_pgm(args.map_dir / map_yaml["image"])[::-1, :] < 128
    on_disk_keep = read_pgm(args.map_dir / "keepout_mask.pgm")[::-1, :]
    mres = float(yaml.safe_load((args.map_dir / "keepout_mask.yaml").read_text())["resolution"])
    mgrid, _, mdrivable = rasterise(layout, mres, margin=5.0)
    gen = json.loads((args.map_dir / "generation_report.json").read_text())
    expected_keep = keepout_mask_pixels(mgrid, mdrivable, float(gen.get("keepout_buffer_m", 0.6)))
    check("maps_up_to_date_with_layout",
          on_disk_occ.shape == obstacles.shape and np.array_equal(on_disk_occ, obstacles)
          and on_disk_keep.shape == expected_keep.shape and np.array_equal(on_disk_keep, expected_keep),
          "regenerate with scripts/generate_campus.py if this fails")

    wps = yaml.safe_load(args.waypoints.read_text())
    gx, gy = grid.cell_centres()
    free = drivable & ~obstacles
    for name, wp in wps["waypoints"].items():
        poly = footprint_polygon(float(wp["x"]), float(wp["y"]), float(wp["yaw"]), float(v["rear_overhang"]),
                                 float(v["body_length"]) - float(v["rear_overhang"]), float(v["body_width"]) / 2)
        samples = [(poly[i][0] * (1 - t) + poly[(i + 1) % 4][0] * t, poly[i][1] * (1 - t) + poly[(i + 1) % 4][1] * t)
                   for i in range(4) for t in np.linspace(0, 1, 6)]
        samples.append((float(wp["x"]), float(wp["y"])))
        bad = []
        for sx, sy in samples:
            r, c = grid.world_to_cell(sx, sy)
            if not grid.in_bounds(r, c) or not free[r, c]:
                bad.append((round(sx, 2), round(sy, 2)))
        check(f"waypoint_footprint_on_road:{name}", not bad, bad or None)

    half = float(v["body_width"]) / 2.0
    radius_cells = int(math.ceil(half / res))
    corridor = erode(free, radius_cells)
    for rname, route in wps["routes"].items():
        a, b = wps["waypoints"][route["start"]], wps["waypoints"][route["goal"]]
        ca, cb = grid.world_to_cell(a["x"], a["y"]), grid.world_to_cell(b["x"], b["y"])
        check(f"route_connected_for_cart_width:{rname}", connected(corridor, ca, cb),
              f"{route['start']} -> {route['goal']}")

    min_width = float(v["body_width"]) + 2 * 0.5
    for f in layout.of_kind("road"):
        check(f"road_width_ok:{f.name}", float(f.props["width"]) >= min_width,
              f"{f.props['width']} m >= {min_width} m (body + 2 x 0.5 m)")

    lay = args.layout.resolve()
    report = {"layout": str(lay.relative_to(ROOT)) if lay.is_relative_to(ROOT) else lay.name,
              "provisional": provisional, "checks": checks,
              "passed": all(c["passed"] for c in checks)}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(f"\n{'ALL CHECKS PASSED' if report['passed'] else 'SOME CHECKS FAILED'} -> {args.out.name}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
