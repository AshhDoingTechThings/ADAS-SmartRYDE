"""Coordinate transforms for the VJIT mapping pipeline.

WGS 84 (EPSG:4326) <-> UTM 44N (EPSG:32644) <-> local ENU tangent plane (mapping/config/local_frame.yaml).

The ENU maths is the simulator's own (``adas_campus_navigation.campus_geometry``), so a point placed by
this pipeline lands at the same ``map``-frame position in Gazebo, Nav2 and the dashboard. pyproj provides
UTM and an independent cross-check of the ENU transform.

    python -m mapping.scripts.transform_coordinates --check
    python -m mapping.scripts.transform_coordinates --lat 17.345658 --lon 78.323985
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml
from pyproj import CRS, Proj, Transformer

MAPPING_DIR = Path(__file__).resolve().parents[1]
WORKSPACE = MAPPING_DIR.parent
sys.path.insert(0, str(WORKSPACE / "src" / "adas_campus_navigation"))
from adas_campus_navigation.campus_geometry import geodetic_to_enu  # noqa: E402

DEFAULT_FRAME = MAPPING_DIR / "config" / "local_frame.yaml"


@dataclass(frozen=True)
class LocalFrame:
    lat0: float
    lon0: float
    h0: float
    geographic_crs: str
    projected_crs: str

    @property
    def datum(self) -> dict:
        """The ``properties.datum`` block understood by campus_geometry.load_layout."""
        return {
            "lat": self.lat0,
            "lon": self.lon0,
            "height": self.h0,
            "kind": "ARBITRARY local ENU origin (mapping/config/local_frame.yaml), NOT a surveyed control point",
        }


def load_frame(path: Path = DEFAULT_FRAME) -> LocalFrame:
    cfg = yaml.safe_load(Path(path).read_text())
    o = cfg["local_frame"]["origin"]
    return LocalFrame(
        float(o["lat"]), float(o["lon"]), float(o["h_ellipsoid_m"]), cfg["geographic_crs"], cfg["projected_crs"]
    )


def utm_zone(lon: float) -> int:
    return int(math.floor((lon + 180.0) / 6.0)) + 1


def to_enu(frame: LocalFrame, lon: float, lat: float) -> tuple[float, float]:
    e, n, _ = geodetic_to_enu(lat, lon, 0.0, frame.lat0, frame.lon0, frame.h0)
    return e, n


def _topocentric(frame: LocalFrame) -> Transformer:
    return Transformer.from_pipeline(
        "+proj=pipeline +step +proj=cart +ellps=WGS84 "
        f"+step +proj=topocentric +ellps=WGS84 +lat_0={frame.lat0} +lon_0={frame.lon0} +h_0={frame.h0}"
    )


def from_enu(frame: LocalFrame, x: float, y: float) -> tuple[float, float]:
    """Inverse of :func:`to_enu` for points on the h = 0 surface (returns lon, lat)."""
    t = _topocentric(frame)
    # The h = 0 surface is slightly below the tangent plane; iterate on the up component.
    u = 0.0
    lon = lat = 0.0
    for _ in range(5):
        lon, lat, h = t.transform(x, y, u, direction="INVERSE")
        u -= h
    return lon, lat


def utm_transformer(frame: LocalFrame) -> Transformer:
    return Transformer.from_crs(frame.geographic_crs, frame.projected_crs, always_xy=True)


def check(frame: LocalFrame) -> dict:
    """Verify the CRS choice and the agreement between the two ENU implementations."""
    crs = CRS.from_user_input(frame.projected_crs)
    zone = utm_zone(frame.lon0)
    expected = f"EPSG:{32600 + zone}" if frame.lat0 >= 0 else f"EPSG:{32700 + zone}"
    utm = utm_transformer(frame)
    topo = _topocentric(frame)
    # Corners of a 600 m x 600 m box around the origin: larger than the campus.
    worst_enu = 0.0
    worst_dist = 0.0
    pts = []
    for dx in (-300.0, 300.0):
        for dy in (-300.0, 300.0):
            lon, lat = from_enu(frame, dx, dy)
            x, y = to_enu(frame, lon, lat)
            xt, yt, _ = topo.transform(lon, lat, 0.0)
            worst_enu = max(worst_enu, math.hypot(x - xt, y - yt), math.hypot(x - dx, y - dy))
            pts.append((lon, lat, x, y))
    for (lo1, la1, x1, y1), (lo2, la2, x2, y2) in zip(pts, pts[1:], strict=False):
        e1, n1 = utm.transform(lo1, la1)
        e2, n2 = utm.transform(lo2, la2)
        d_utm = math.hypot(e2 - e1, n2 - n1)
        d_enu = math.hypot(x2 - x1, y2 - y1)
        worst_dist = max(worst_dist, abs(d_utm - d_enu) / d_enu)
    factors = Proj(crs).get_factors(frame.lon0, frame.lat0)
    return {
        "origin": {"lat": frame.lat0, "lon": frame.lon0},
        "utm_zone_from_longitude": zone,
        "expected_epsg": expected,
        "configured_projected_crs": frame.projected_crs,
        "projected_crs_ok": expected == frame.projected_crs,
        "utm_point_scale_factor_at_origin": round(factors.meridional_scale, 6),
        "utm_grid_convergence_deg_at_origin": round(factors.meridian_convergence, 4),
        "enu_implementations_max_disagreement_m": worst_enu,
        "utm_vs_enu_distance_max_relative_difference": worst_dist,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frame", type=Path, default=DEFAULT_FRAME)
    ap.add_argument("--lat", type=float)
    ap.add_argument("--lon", type=float)
    ap.add_argument("--check", action="store_true", help="validate the CRS choice and ENU implementation")
    a = ap.parse_args(argv)
    frame = load_frame(a.frame)
    if a.check:
        r = check(frame)
        print(json.dumps(r, indent=2))
        return 0 if r["projected_crs_ok"] and r["enu_implementations_max_disagreement_m"] < 1e-3 else 1
    if a.lat is None or a.lon is None:
        ap.error("--lat and --lon are required unless --check is given")
    e, n = utm_transformer(frame).transform(a.lon, a.lat)
    x, y = to_enu(frame, a.lon, a.lat)
    print(
        json.dumps(
            {
                "wgs84": {"lat": a.lat, "lon": a.lon},
                "utm44n": {"easting": round(e, 3), "northing": round(n, 3)},
                "local_enu": {"x_east": round(x, 3), "y_north": round(y, 3)},
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
