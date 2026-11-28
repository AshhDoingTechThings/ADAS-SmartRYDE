"""GIS build, validation, road graph and occupancy export.

The real campus has no verified road geometry, so the graph and grid are exercised on synthetic roads
placed in the local frame. Synthetic data lives only in pytest's tmp_path.
"""

from __future__ import annotations

import json
import math
import shutil

import pytest

from mapping.scripts import build_campus_geojson as B
from mapping.scripts import build_road_graph as RG
from mapping.scripts import generate_occupancy_grid as OG
from mapping.scripts import gis_schema as S
from mapping.scripts import validate_gis_map as V
from mapping.scripts.transform_coordinates import from_enu, load_frame


# ----------------------------------------------------------------------------- real data
def test_committed_gis_validates_and_status_is_honest():
    r = V.validate(S.GIS_DIR, require_gpkg=shutil.which("ogr2ogr") is not None or (S.GIS_DIR / S.GPKG_NAME).exists())
    assert r["result"] == "PASS", r["errors"]
    assert r["map_status"] == "VISUAL REFERENCE ONLY"
    assert "roads" in r["missing_layers"]
    assert r["gps_vs_boundary"]["all_inside"]


def test_committed_layers_are_reproducible(tmp_path):
    B.build(gis_dir=tmp_path, gpkg=False)
    for p in sorted(S.GIS_DIR.glob("*.geojson")):
        assert (tmp_path / p.name).read_text() == p.read_text(), f"{p.name} differs from a fresh build"
    assert sorted(x.name for x in tmp_path.glob("*.geojson")) == sorted(x.name for x in S.GIS_DIR.glob("*.geojson"))


def test_no_osm_road_crosses_the_campus_interior():
    summary = json.loads((S.GIS_DIR / "build_summary.json").read_text())
    assert summary["osm_roads_inside_boundary"] == []


def test_real_data_refuses_graph_and_grid(tmp_path):
    with pytest.raises(RG.NoRoadData):
        RG.run(S.GIS_DIR, tmp_path)
    with pytest.raises(OG.NoDrivableData):
        OG.export_layout(S.GIS_DIR)


# ----------------------------------------------------------------------------- synthetic roads
def _feature(fid, enu_pts, width=4.0, confidence="ESTIMATED", **extra):
    f = load_frame()
    props = {
        "feature_id": fid,
        "feature_type": "road",
        "name": fid,
        "geometry_source": "synthetic test",
        "source_file": "test",
        "confidence": confidence,
        "verification_status": "TEST",
        "measured_or_estimated": "ESTIMATED",
        "notes": "",
        "width_m": width,
        **extra,
    }
    return {
        "type": "Feature",
        "properties": props,
        "geometry": {"type": "LineString", "coordinates": [list(from_enu(f, x, y)) for x, y in enu_pts]},
    }


def _write_roads(d, feats):
    S.write_layer("roads", feats, {"crs": "EPSG:4326"}, d)


def test_t_junction_graph(tmp_path):
    _write_roads(tmp_path, [_feature("R1", [(0, 0), (100, 0)]), _feature("R2", [(50, 0), (50, 60)])])
    s = RG.run(tmp_path, tmp_path / "graph")
    assert (s["nodes"], s["edges"], s["junctions"], s["dead_ends"], s["components"]) == (4, 3, 1, 3, 1)
    assert s["total_length_m"] == pytest.approx(160.0, abs=0.05)
    assert s["issues"] == []
    gj = json.loads((tmp_path / "graph" / "road_graph.geojson").read_text())
    assert sum(f["properties"]["element"] == "edge" for f in gj["features"]) == 3


def test_graph_flags_narrow_sharp_and_disconnected(tmp_path):
    limits = RG.vehicle_limits()
    narrow = limits["required_corridor_width_m"] - 0.1
    _write_roads(
        tmp_path,
        [
            _feature("NARROW", [(0, 0), (30, 0)], width=narrow),
            _feature("BEND", [(0, 50), (2, 50), (2, 52)]),  # ~1.4 m radius, below the planner minimum
            _feature("ISLAND", [(200, 200), (230, 200)]),
        ],
    )
    s = RG.run(tmp_path, tmp_path / "g")
    kinds = {i["type"] for i in s["issues"]}
    assert {"TOO_NARROW", "SHARP_BEND", "DISCONNECTED"} <= kinds


def test_graph_never_assumes_a_width(tmp_path):
    f = _feature("NOWIDTH", [(0, 0), (10, 0)])
    del f["properties"]["width_m"]
    _write_roads(tmp_path, [f])
    with pytest.raises(ValueError, match="width_m"):
        RG.run(tmp_path, tmp_path / "g")


def test_vehicle_limits_come_from_config():
    lim = RG.vehicle_limits()
    assert lim["required_corridor_width_m"] == pytest.approx(1.20 + 2 * 0.05)
    assert lim["min_turning_radius_m"] == pytest.approx(3.2)


def test_occupancy_export_uses_simulator_generator(tmp_path):
    _write_roads(tmp_path, [_feature("R1", [(0, 0), (40, 0)], width=5.0)])
    rc = OG.main(
        [
            "--gis-dir",
            str(tmp_path),
            "--out-layout",
            str(tmp_path / "layout.geojson"),
            "--map-dir",
            str(tmp_path / "map"),
            "--world-file",
            str(tmp_path / "w.sdf"),
        ]
    )
    assert rc == 0
    rep = json.loads((tmp_path / "map" / "generation_report.json").read_text())
    # round end caps: the simulator rasterises a road as all cells within width/2 of the centreline
    assert rep["drivable_area_m2"] == pytest.approx(40 * 5.0 + math.pi * 2.5**2, rel=0.03)
    assert rep["provisional"] is True  # nothing here is verified
    assert (tmp_path / "map" / "keepout_mask.pgm").exists() and (tmp_path / "w.sdf").exists()
    layout = json.loads((tmp_path / "layout.geojson").read_text())
    assert layout["properties"]["datum"]["lat"] == load_frame().lat0


# ----------------------------------------------------------------------------- validator negatives
def _copy_real(tmp_path):
    for p in S.GIS_DIR.glob("*.geojson"):
        shutil.copy(p, tmp_path / p.name)
    return tmp_path


def _mutate(path, fn):
    fc = json.loads(path.read_text())
    fn(fc)
    path.write_text(json.dumps(fc))


@pytest.mark.parametrize(
    "mutation,needle",
    [
        (lambda fc: fc["features"][0]["properties"].pop("confidence"), "missing attribute confidence"),
        (lambda fc: fc["features"][0]["properties"].update(confidence="SURVEYED"), "confidence 'SURVEYED'"),
        (
            lambda fc: fc["features"][0]["properties"].update(confidence="VERIFIED_SURVEY"),
            "without a verification_reference",
        ),
        (lambda fc: fc["features"][0]["properties"].update(geometry_source="traced from Google Maps"), "Google"),
        (lambda fc: fc["metadata"].pop("licence"), "licence"),
        (
            lambda fc: fc["features"][0]["geometry"].update(
                coordinates=[[[lat, lon] for lon, lat in fc["features"][0]["geometry"]["coordinates"][0]]]
            ),
            "implausible",
        ),
    ],
)
def test_validator_rejects_bad_attributes(tmp_path, mutation, needle):
    d = _copy_real(tmp_path)
    _mutate(d / "campus_boundary.geojson", mutation)
    r = V.validate(d, require_gpkg=False)
    assert r["result"] == "FAIL" and any(needle in e for e in r["errors"]), r["errors"]


def test_validator_rejects_empty_layer(tmp_path):
    d = _copy_real(tmp_path)
    (d / "buildings.geojson").write_text(
        json.dumps({"type": "FeatureCollection", "metadata": {"crs": "EPSG:4326"}, "features": []})
    )
    assert any("empty layer" in e for e in V.validate(d, require_gpkg=False)["errors"])


def test_status_levels():
    f = lambda c: {"properties": {"confidence": c}}  # noqa: E731
    assert V.map_status({})[0] == "VISUAL REFERENCE ONLY"
    assert V.map_status({"roads": {"features": [f("ESTIMATED")]}})[0] == "GEOREFERENCED PRELIMINARY MAP"
    assert V.map_status({"roads": {"features": [f("ESTIMATED"), f("VERIFIED_GPS")]}})[0].startswith("METRIC")
    assert V.map_status({"roads": {"features": [f("VERIFIED_SURVEY")]}})[0] == "SURVEY-VERIFIED CAMPUS MAP"


def test_write_layer_refuses_empty(tmp_path):
    with pytest.raises(ValueError):
        S.write_layer("roads", [], {}, tmp_path)
