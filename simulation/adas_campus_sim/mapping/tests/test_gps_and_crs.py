"""GPS control-point table and coordinate transforms (no raw evidence needed)."""

from __future__ import annotations

import copy
import csv
import math

import pytest

from mapping.scripts import extract_gps_evidence as gps
from mapping.scripts import transform_coordinates as tc


@pytest.fixture(scope="module")
def rows():
    return gps.read_points()


@pytest.fixture(scope="module")
def header():
    with open(gps.CSV_PATH, newline="", encoding="utf-8") as fh:
        return next(csv.reader(fh))


def test_committed_table_is_consistent(rows, header):
    assert gps.validate(rows, header) == []


def test_required_columns_first_and_in_order(header):
    assert header[: len(gps.REQUIRED_COLUMNS)] == gps.REQUIRED_COLUMNS


def test_every_point_is_a_camera_position_until_verified(rows):
    # No landmark, building or road point has been independently verified yet.
    assert {r["coordinate_type"] for r in rows} == {"CAMERA_CAPTURE_POSITION"}
    assert all(r["verification_status"].endswith("POSITION_UNVERIFIED") for r in rows)


def test_duplicates_and_fix_groups(rows):
    fixes = gps.unique_fixes(rows)
    assert len(rows) == 19
    assert len(fixes) == 15
    # GPS-07, GPS-08 and GPS-12 share one stale fix; duplicates are counted once.
    assert {r["point_id"] for r in rows if r["position_fix_group"] == "F07"} == {"GPS-07", "GPS-08", "GPS-12"}
    assert "GPS-13" not in {r["point_id"] for r in fixes}


def _bad(rows, pid, **changes):
    out = copy.deepcopy(rows)
    for r in out:
        if r["point_id"] == pid:
            r.update(changes)
    return out


@pytest.mark.parametrize(
    "pid,changes,needle",
    [
        ("GPS-02", {"latitude": "71.345849", "printed_latitude": "71.345849"}, "plausibility"),
        ("GPS-02", {"latitude": "17.34585"}, "printed text"),
        ("GPS-02", {"coordinate_type": "VERIFIED_LANDMARK"}, "without an independent"),
        ("GPS-02", {"coordinate_type": "SURVEYED"}, "coordinate_type"),
        ("GPS-13", {"duplicate_status": "DUPLICATE_OF_GPS-99"}, "missing GPS-99"),
        ("GPS-05", {"coordinate_confidence": "MEDIUM"}, "stated accuracy 71.3"),
        ("GPS-06", {"coordinate_confidence": "HIGH"}, "no stated accuracy"),
        ("GPS-08", {"latitude": "17.344217", "printed_latitude": "17.344217"}, "differ from GPS-07"),
    ],
)
def test_validation_catches_errors(rows, pid, changes, needle):
    issues = gps.validate(_bad(rows, pid, **changes))
    assert any(needle in i for i in issues), issues


def test_unknown_coordinates_are_allowed_but_not_used(rows):
    r2 = _bad(
        rows, "GPS-11", latitude="UNKNOWN", longitude="UNKNOWN", printed_latitude="UNKNOWN", printed_longitude="UNKNOWN"
    )
    assert gps.validate(r2) == []
    assert "GPS-11" not in {r["point_id"] for r in gps.unique_fixes(r2)}


def test_spread_matches_campus_scale(rows):
    s = gps.spread(rows)
    assert s["unique_position_fixes"] == 15
    assert 250 < s["extent_m"]["north_south"] < 300
    assert s["extent_m"]["east_west"] < 80


# ----------------------------------------------------------------------------- CRS
def test_crs_choice_and_enu_agreement():
    r = tc.check(tc.load_frame())
    assert r["utm_zone_from_longitude"] == 44 and r["projected_crs_ok"]
    assert r["enu_implementations_max_disagreement_m"] < 1e-6
    # Campus is near the zone edge: UTM distances are ~0.06 % long, so ENU is the metric frame.
    assert 4e-4 < r["utm_vs_enu_distance_max_relative_difference"] < 8e-4


def test_enu_origin_and_round_trip():
    f = tc.load_frame()
    assert tc.to_enu(f, f.lon0, f.lat0) == pytest.approx((0.0, 0.0), abs=1e-9)
    for x, y in [(0, 0), (120.5, -250.25), (-300, 300)]:
        lon, lat = tc.from_enu(f, x, y)
        assert tc.to_enu(f, lon, lat) == pytest.approx((x, y), abs=1e-6)


def test_enu_scale_sanity():
    f = tc.load_frame()
    # 0.001 deg of latitude near 17.35 N is about 110.7 m on WGS 84.
    _, n = tc.to_enu(f, f.lon0, f.lat0 + 0.001)
    assert n == pytest.approx(110.69, abs=0.05)
    e, _ = tc.to_enu(f, f.lon0 + 0.001, f.lat0)
    assert e == pytest.approx(111.32 * math.cos(math.radians(f.lat0)), abs=0.1)
