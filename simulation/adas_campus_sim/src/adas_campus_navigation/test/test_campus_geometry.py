"""Tests for campus geometry, ENU conversion and scenario metrics."""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from adas_campus_navigation import scenario_metrics as M
from adas_campus_navigation.campus_geometry import (Grid, geodetic_to_enu, load_layout, rasterise, read_pgm,
                                                    write_pgm_map)

WS = Path(__file__).resolve().parents[3]
LAYOUT = WS / "maps" / "provisional_campus_layout.geojson"
TEMPLATE = WS / "maps" / "campus_layout.template.geojson"


def test_enu_origin_and_scale():
    assert geodetic_to_enu(17.0, 78.0, 0.0, 17.0, 78.0) == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
    e, n, _ = geodetic_to_enu(17.0 + 1e-4, 78.0, 0.0, 17.0, 78.0)      # ~11.07 m north
    assert abs(e) < 1e-3 and n == pytest.approx(11.07, abs=0.05)
    e, n, _ = geodetic_to_enu(17.0, 78.0 + 1e-4, 0.0, 17.0, 78.0)      # ~10.65 m east at 17 deg
    assert e == pytest.approx(10.65, abs=0.05) and abs(n) < 1e-2


def test_provisional_layout_is_labelled_provisional():
    lay = load_layout(LAYOUT)
    assert lay.meta["verified"] is False
    assert "PROVISIONAL" in lay.meta["title"] and "NOT AN ACCURATE VJIT MAP" in lay.meta["title"]
    assert lay.meta["coordinate_frame"] == "LOCAL_ENU_METRES" and lay.meta["datum"] is None
    assert all(not f.props.get("verified", False) for f in lay.features)
    names = {f.name for f in lay.of_kind("building")}
    assert any(n.startswith("A-BLOCK") for n in names) and any(n.startswith("C-BLOCK") for n in names)
    assert all("PLACEHOLDER" in n for n in names)


def test_template_has_no_invented_coordinates():
    data = json.loads(TEMPLATE.read_text())
    assert data["properties"]["coordinate_frame"] == "WGS84"
    assert all(f["geometry"] is None for f in data["features"]), "template must not contain coordinates"
    assert data["properties"]["datum"]["lat"] is None


def test_wgs84_layout_conversion(tmp_path):
    lay = {"type": "FeatureCollection",
           "properties": {"coordinate_frame": "WGS84", "datum": {"lat": 10.0, "lon": 20.0}},
           "features": [{"type": "Feature", "properties": {"kind": "road", "name": "r", "width": 6},
                         "geometry": {"type": "LineString", "coordinates": [[20.0, 10.0], [20.0, 10.001]]}}]}
    p = tmp_path / "l.geojson"
    p.write_text(json.dumps(lay))
    f = load_layout(p).features[0]
    assert f.coords[0] == pytest.approx((0.0, 0.0), abs=1e-6)
    assert f.coords[1][1] == pytest.approx(110.6, abs=0.3)


def test_rasterise_roads_are_drivable_and_buildings_not():
    lay = load_layout(LAYOUT)
    grid, obstacles, drivable = rasterise(lay, 0.5)
    def cell(x, y):
        return grid.world_to_cell(x, y)
    assert drivable[cell(18.0, 0.0)] and not obstacles[cell(18.0, 0.0)]       # on MAIN-ROAD
    assert obstacles[cell(70.0, 30.0)] and not drivable[cell(70.0, 30.0)]     # inside B-BLOCK
    assert not drivable[cell(18.0, 20.0)]                                     # canteen / off-road


def test_pgm_roundtrip(tmp_path):
    g = Grid(0.0, 0.0, 1.0, 4, 3)
    occ = np.zeros((3, 4), dtype=bool)
    occ[0, 0] = True                     # bottom-left in map coordinates
    pgm, yml = write_pgm_map(tmp_path / "m", g, occ, "test")
    img = read_pgm(pgm)
    assert img.shape == (3, 4) and img[-1, 0] == 0 and img[0, 0] == 254   # PGM row 0 = top
    assert "origin: [0.000, 0.000, 0.0]" in yml.read_text()


def test_metrics_clearance_and_curvature():
    body = M.footprint_polygon(0.0, 0.0, 0.0)
    box = M.rect_polygon(4.05, 0.0, 2.0, 1.0, 0.0)           # 1 m beyond the bumper (x=2.05)
    assert M.polygon_distance(body, box) == pytest.approx(1.0)
    assert M.polygon_distance(body, M.rect_polygon(1.0, 0.0, 1.0, 1.0, 0.0)) == 0.0
    assert M.polygon_circle_distance(body, (2.05 + 1.25, 0.0), 0.25) == pytest.approx(1.0)
    r = 4.0
    pts = [(r * math.sin(t), r * (1 - math.cos(t))) for t in np.linspace(0, 1.5, 200)]
    assert M.max_path_curvature(pts, 0.5) == pytest.approx(1 / r, rel=0.02)
    poses = [(r * math.sin(t), r * (1 - math.cos(t)), t) for t in np.linspace(0, 1.5, 300)]
    assert M.min_executed_turning_radius(poses, 1.0) == pytest.approx(r, rel=0.02)
    spin = [(0.0, 0.0, t) for t in np.linspace(0, 3, 50)] + [(0.01 * i, 0.0, 3.0) for i in range(200)]
    assert M.min_executed_turning_radius(spin, 1.0) < 1.0, "rotation in place must look infeasible"


def test_graded_keepout_mask_has_non_lethal_buffer_band():
    """Road = free, a band just outside the road = non-lethal, far away = lethal (prevents "Start occupied")."""
    from adas_campus_navigation.campus_geometry import (KEEPOUT_BUFFER, KEEPOUT_FREE, KEEPOUT_LETHAL,
                                                        keepout_mask_pixels)
    g = Grid(0.0, 0.0, 0.2, 50, 50)
    drivable = np.zeros((50, 50), dtype=bool)
    drivable[:, 20:30] = True                                  # a 2 m wide "road" (x 4.0-6.0 m)
    pix = keepout_mask_pixels(g, drivable, buffer_m=0.6)
    assert (pix[drivable] == KEEPOUT_FREE).all()
    assert pix[25, 18] == KEEPOUT_BUFFER and pix[25, 17] == KEEPOUT_BUFFER   # 0.2-0.6 m outside the edge
    assert pix[25, 15] == KEEPOUT_LETHAL and pix[25, 0] == KEEPOUT_LETHAL    # beyond the band
    band = (pix == KEEPOUT_BUFFER).sum(axis=1)[25]
    assert band == 6                                                         # 3 cells on each side
