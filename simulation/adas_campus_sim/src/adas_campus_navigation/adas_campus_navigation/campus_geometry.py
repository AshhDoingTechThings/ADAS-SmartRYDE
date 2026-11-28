"""Campus geometry: load a campus layout GeoJSON, convert to a local metric
frame, rasterise occupancy / keep-out maps and emit Gazebo SDF.

Two coordinate modes are supported (declared in the FeatureCollection's
top-level ``properties.coordinate_frame``):

* ``LOCAL_ENU_METRES`` - coordinates are already x=east, y=north metres in the
  simulation ``map`` frame.  Used by the PROVISIONAL blockout.
* ``WGS84`` - RFC 7946 lon/lat degrees.  A ``datum`` (lat, lon, height) must be
  given in ``properties.datum``; coordinates are converted to a local
  East-North-Up frame tangent at that datum (WGS84 ellipsoid, exact
  geodetic->ECEF->ENU transform, no projection approximation).

Feature ``properties.kind`` values understood:
    road            LineString centreline + ``width``            (drivable)
    drivable_area   Polygon                                      (drivable)
    footpath        LineString + ``width`` or Polygon            (not drivable, visual only)
    landmark_area   Polygon, flat coloured area                  (not drivable, visual only)
    building        Polygon + ``height``                         (obstacle)
    wall            LineString + ``width`` + ``height``          (obstacle)
    tree            Point + ``radius`` (trunk) [+ ``canopy_radius``] (obstacle)
    pole            Point + ``radius`` + ``height`` (lamp post / bollard, obstacle)
    parked_vehicle  Point + ``length``/``width``/``height``/``yaw`` (obstacle)

This module only depends on numpy and the standard library so that it can be
used by offline scripts, unit tests and ROS nodes alike.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Sequence

import numpy as np

# --------------------------------------------------------------------------
# WGS84 -> local ENU
# --------------------------------------------------------------------------
_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def geodetic_to_ecef(lat_deg: float, lon_deg: float, h: float = 0.0) -> np.ndarray:
    """Convert WGS84 geodetic coordinates to Earth-Centred Earth-Fixed metres."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * math.sin(lat) ** 2)
    return np.array([
        (n + h) * math.cos(lat) * math.cos(lon),
        (n + h) * math.cos(lat) * math.sin(lon),
        (n * (1.0 - _WGS84_E2) + h) * math.sin(lat),
    ])


def geodetic_to_enu(lat_deg: float, lon_deg: float, h: float,
                    lat0_deg: float, lon0_deg: float, h0: float = 0.0) -> tuple[float, float, float]:
    """Convert a WGS84 point to East-North-Up metres relative to a datum."""
    d = geodetic_to_ecef(lat_deg, lon_deg, h) - geodetic_to_ecef(lat0_deg, lon0_deg, h0)
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    sl, cl = math.sin(lat0), math.cos(lat0)
    so, co = math.sin(lon0), math.cos(lon0)
    e = -so * d[0] + co * d[1]
    n = -sl * co * d[0] - sl * so * d[1] + cl * d[2]
    u = cl * co * d[0] + cl * so * d[1] + sl * d[2]
    return float(e), float(n), float(u)


# --------------------------------------------------------------------------
# Layout model
# --------------------------------------------------------------------------
@dataclass
class Feature:
    """One campus feature in the local metric frame."""

    kind: str
    name: str
    geometry_type: str
    coords: list  # list[(x, y)] for lines/polygons, (x, y) for points
    props: dict[str, Any] = field(default_factory=dict)

    @property
    def provisional(self) -> bool:
        return not bool(self.props.get("verified", False))


@dataclass
class CampusLayout:
    """A parsed campus layout in the local metric ``map`` frame."""

    features: list[Feature]
    meta: dict[str, Any]

    def of_kind(self, *kinds: str) -> list[Feature]:
        return [f for f in self.features if f.kind in kinds]

    def bounds(self, margin: float = 0.0) -> tuple[float, float, float, float]:
        """Return (xmin, ymin, xmax, ymax) over all feature geometry."""
        xs: list[float] = []
        ys: list[float] = []
        for f in self.features:
            pts = [f.coords] if f.geometry_type == "Point" else f.coords
            for x, y in pts:
                pad = float(f.props.get("width", 0.0)) / 2.0 + float(f.props.get("canopy_radius", f.props.get("radius", 0.0)))
                pad = max(pad, float(f.props.get("length", 0.0)) / 2.0)
                xs += [x - pad, x + pad]
                ys += [y - pad, y + pad]
        if not xs:
            raise ValueError("layout has no geometry")
        return min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin


def _ring(coords: Sequence) -> list[tuple[float, float]]:
    pts = [(float(p[0]), float(p[1])) for p in coords]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    return pts


def load_layout(path: str | Path) -> CampusLayout:
    """Load a campus GeoJSON file and return it in the local metric frame."""
    data = json.loads(Path(path).read_text())
    meta = dict(data.get("properties", {}))
    frame = meta.get("coordinate_frame", "LOCAL_ENU_METRES")
    if frame not in ("LOCAL_ENU_METRES", "WGS84"):
        raise ValueError(f"unsupported coordinate_frame {frame!r}")
    datum = meta.get("datum")
    if frame == "WGS84":
        if not datum or "lat" not in datum or "lon" not in datum:
            raise ValueError("WGS84 layouts need properties.datum {lat, lon[, height]}")

    def conv(p: Sequence) -> tuple[float, float]:
        if frame == "LOCAL_ENU_METRES":
            return float(p[0]), float(p[1])
        e, n, _ = geodetic_to_enu(float(p[1]), float(p[0]), float(p[2]) if len(p) > 2 else 0.0,
                                  float(datum["lat"]), float(datum["lon"]), float(datum.get("height", 0.0)))
        return e, n

    feats: list[Feature] = []
    for raw in data.get("features", []):
        geom = raw.get("geometry")
        props = dict(raw.get("properties", {}))
        if geom is None:  # template rows carry no geometry yet
            continue
        gtype = geom["type"]
        if gtype == "Point":
            coords: Any = conv(geom["coordinates"])
        elif gtype == "LineString":
            coords = [conv(p) for p in geom["coordinates"]]
        elif gtype == "Polygon":
            coords = [conv(p) for p in _ring(geom["coordinates"][0])]
        else:
            raise ValueError(f"unsupported geometry type {gtype!r} in feature {props.get('name')}")
        feats.append(Feature(kind=str(props.get("kind", "unknown")), name=str(props.get("name", "")),
                             geometry_type=gtype, coords=coords, props=props))
    meta["coordinate_frame_input"] = frame
    return CampusLayout(features=feats, meta=meta)


# --------------------------------------------------------------------------
# Rasterisation
# --------------------------------------------------------------------------
@dataclass
class Grid:
    """A regular grid aligned with the map frame; row 0 is the *bottom* row."""

    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int

    @classmethod
    def from_bounds(cls, bounds: tuple[float, float, float, float], resolution: float) -> "Grid":
        xmin, ymin, xmax, ymax = bounds
        w = int(math.ceil((xmax - xmin) / resolution))
        h = int(math.ceil((ymax - ymin) / resolution))
        return cls(xmin, ymin, resolution, w, h)

    def cell_centres(self) -> tuple[np.ndarray, np.ndarray]:
        xs = self.origin_x + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.origin_y + (np.arange(self.height) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        """Return (row, col) of the cell containing (x, y)."""
        return (int((y - self.origin_y) / self.resolution), int((x - self.origin_x) / self.resolution))

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width


def _points_in_polygon(px: np.ndarray, py: np.ndarray, poly: Sequence[tuple[float, float]]) -> np.ndarray:
    """Vectorised even-odd point-in-polygon test."""
    inside = np.zeros(px.shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if y1 == y2:
            continue
        cond = (py >= min(y1, y2)) & (py < max(y1, y2))
        xint = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cond & (px < xint)
    return inside


def _dist_to_segment(px: np.ndarray, py: np.ndarray, a: tuple[float, float], b: tuple[float, float]) -> np.ndarray:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 == 0.0:
        return np.hypot(px - ax, py - ay)
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


def rect_polygon(cx: float, cy: float, length: float, width: float, yaw: float) -> list[tuple[float, float]]:
    """Corners of a yawed rectangle centred on (cx, cy)."""
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2.0, width / 2.0
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def feature_mask(f: Feature, gx: np.ndarray, gy: np.ndarray, inflate: float = 0.0) -> np.ndarray:
    """Boolean mask of grid cells covered by feature *f* (optionally inflated)."""
    if f.geometry_type == "LineString":
        half = float(f.props.get("width", 0.0)) / 2.0 + inflate
        m = np.zeros(gx.shape, dtype=bool)
        for a, b in zip(f.coords[:-1], f.coords[1:]):
            m |= _dist_to_segment(gx, gy, a, b) <= half
        return m
    if f.geometry_type == "Polygon":
        return _points_in_polygon(gx, gy, f.coords)
    if f.geometry_type == "Point":
        x, y = f.coords
        if f.kind == "parked_vehicle":
            poly = rect_polygon(x, y, float(f.props.get("length", 4.2)), float(f.props.get("width", 1.8)),
                                float(f.props.get("yaw", 0.0)))
            return _points_in_polygon(gx, gy, poly)
        r = float(f.props.get("radius", 0.3)) + inflate
        return np.hypot(gx - x, gy - y) <= r
    raise ValueError(f.geometry_type)


OBSTACLE_KINDS = ("building", "wall", "tree", "pole", "parked_vehicle")
DRIVABLE_KINDS = ("road", "drivable_area")


def rasterise(layout: CampusLayout, resolution: float, margin: float = 5.0) -> tuple[Grid, np.ndarray, np.ndarray]:
    """Return (grid, obstacle_mask, drivable_mask) for *layout*."""
    grid = Grid.from_bounds(layout.bounds(margin), resolution)
    gx, gy = grid.cell_centres()
    obstacles = np.zeros(gx.shape, dtype=bool)
    drivable = np.zeros(gx.shape, dtype=bool)
    for f in layout.features:
        if f.kind in OBSTACLE_KINDS:
            obstacles |= feature_mask(f, gx, gy)
        elif f.kind in DRIVABLE_KINDS:
            drivable |= feature_mask(f, gx, gy)
    drivable &= ~obstacles
    return grid, obstacles, drivable


def write_pgm_map(path_stem: Path, grid: Grid, occupied: np.ndarray, image_comment: str) -> tuple[Path, Path]:
    """Write a Nav2 ``map_server`` PGM+YAML pair (trinary: 0=occupied, 254=free)."""
    path_stem.parent.mkdir(parents=True, exist_ok=True)
    pgm = path_stem.with_suffix(".pgm")
    yml = path_stem.with_suffix(".yaml")
    img = np.where(occupied, 0, 254).astype(np.uint8)[::-1, :]  # PGM row 0 = top
    image_comment = image_comment.replace("—", "-").encode("ascii", "replace").decode()
    header = f"P5\n# {image_comment}\n{grid.width} {grid.height}\n255\n".encode()
    pgm.write_bytes(header + img.tobytes())
    yml.write_text(
        f"# {image_comment}\n"
        f"image: {pgm.name}\n"
        f"mode: trinary\n"
        f"resolution: {grid.resolution}\n"
        f"origin: [{grid.origin_x:.3f}, {grid.origin_y:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    return pgm, yml


def dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Binary dilation with a disc (numpy only)."""
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > radius_cells * radius_cells or (dx == 0 and dy == 0):
                continue
            ys, yd = slice(max(dy, 0), h + min(dy, 0)), slice(max(-dy, 0), h + min(-dy, 0))
            xs, xd = slice(max(dx, 0), w + min(dx, 0)), slice(max(-dx, 0), w + min(-dx, 0))
            out[yd, xd] |= mask[ys, xs]
    return out


KEEPOUT_FREE, KEEPOUT_BUFFER, KEEPOUT_LETHAL = 254, 127, 0   # PGM pixel values of the keep-out mask


def keepout_mask_pixels(grid: Grid, drivable: np.ndarray, buffer_m: float) -> np.ndarray:
    """Graded keep-out mask (row 0 = bottom): drivable = free, a band of ``buffer_m`` just outside the
    drivable area = high but NON-lethal cost, everything else = lethal. With a hard edge everywhere, a
    small tracking/localisation excursion made the planner report "Start occupied" and strand the cart."""
    pix = np.full(drivable.shape, KEEPOUT_LETHAL, dtype=np.uint8)
    band = dilate(drivable, max(1, int(round(buffer_m / grid.resolution))))
    pix[band] = KEEPOUT_BUFFER
    pix[drivable] = KEEPOUT_FREE
    return pix


def write_scaled_mask(path_stem: Path, grid: Grid, pixels: np.ndarray, image_comment: str) -> tuple[Path, Path]:
    """Write a ``mode: scale`` PGM+YAML (free 254 -> 0, 127 -> ~49, 0 -> 100 occupancy)."""
    path_stem.parent.mkdir(parents=True, exist_ok=True)
    pgm, yml = path_stem.with_suffix(".pgm"), path_stem.with_suffix(".yaml")
    image_comment = image_comment.replace("\u2014", "-").encode("ascii", "replace").decode()
    header = f"P5\n# {image_comment}\n{grid.width} {grid.height}\n255\n".encode()
    pgm.write_bytes(header + pixels[::-1, :].tobytes())
    yml.write_text(
        f"# {image_comment}\n"
        f"image: {pgm.name}\n"
        f"mode: scale\n"
        f"resolution: {grid.resolution}\n"
        f"origin: [{grid.origin_x:.3f}, {grid.origin_y:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.95\n"
        f"free_thresh: 0.05\n"
    )
    return pgm, yml


def read_pgm(path: Path) -> np.ndarray:
    """Read a binary PGM (P5) into a numpy array (row 0 = top)."""
    data = path.read_bytes()
    tokens: list[bytes] = []
    idx = 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b"#":
            idx = data.index(b"\n", idx) + 1
            continue
        end = idx
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[idx:end])
        idx = end
    idx += 1
    if tokens[0] != b"P5":
        raise ValueError("not a binary PGM")
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)


# --------------------------------------------------------------------------
# Gazebo SDF emission
# --------------------------------------------------------------------------
_COLOURS = {
    "road": "0.22 0.22 0.24 1",
    "drivable_area": "0.30 0.30 0.32 1",
    "footpath": "0.62 0.60 0.56 1",
    "landmark_area": "0.75 0.42 0.25 1",
    "wall": "0.70 0.68 0.62 1",
    "hedge": "0.20 0.42 0.18 1",
    "pole": "0.45 0.45 0.48 1",
    "trunk": "0.40 0.27 0.15 1",
    "canopy": "0.18 0.45 0.20 1",
    "parked_vehicle": "0.20 0.35 0.65 1",
}
_BUILDING_PALETTE = ["0.86 0.80 0.68 1", "0.78 0.82 0.86 1", "0.88 0.74 0.62 1", "0.80 0.86 0.76 1",
                     "0.90 0.86 0.80 1", "0.74 0.78 0.90 1"]


def _material(rgba: str) -> str:
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>0.05 0.05 0.05 1</specular></material>"


def _safe(name: str) -> str:
    return "".join(c if c.isalnum() else "_" for c in name).strip("_").lower() or "feature"


def _is_rectangle(poly: Sequence[tuple[float, float]], tol: float = 1e-3) -> bool:
    if len(poly) != 4:
        return False
    for i in range(4):
        a, b, c = np.array(poly[i - 1]), np.array(poly[i]), np.array(poly[(i + 1) % 4])
        v1, v2 = a - b, c - b
        if abs(float(np.dot(v1, v2))) > tol * (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-9):
            return False
    return True


def _rect_params(poly: Sequence[tuple[float, float]]) -> tuple[float, float, float, float, float]:
    p = np.array(poly)
    cx, cy = p.mean(axis=0)
    e1, e2 = p[1] - p[0], p[2] - p[1]
    return float(cx), float(cy), float(np.linalg.norm(e1)), float(np.linalg.norm(e2)), math.atan2(e1[1], e1[0])


def _box_link(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, yaw: float,
              rgba: str, collision: bool) -> str:
    col = (f"<collision name='{name}_col'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>"
           if collision else "")
    return (f"<link name='{name}'><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.5f}</pose>{col}"
            f"<visual name='{name}_vis'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
            f"{_material(rgba)}</visual></link>")


def _polyline_link(name: str, poly: Sequence[tuple[float, float]], z: float, height: float, rgba: str,
                   collision: bool) -> str:
    pts = "".join(f"<point>{x:.3f} {y:.3f}</point>" for x, y in poly)
    geom = f"<geometry><polyline>{pts}<height>{height:.3f}</height></polyline></geometry>"
    col = f"<collision name='{name}_col'>{geom}</collision>" if collision else ""
    return f"<link name='{name}'><pose>0 0 {z:.3f} 0 0 0</pose>{col}<visual name='{name}_vis'>{geom}{_material(rgba)}</visual></link>"


def _strip_links(name: str, coords: Sequence[tuple[float, float]], width: float, z: float, thickness: float,
                 rgba: str, height_for_collision: float | None = None) -> list[str]:
    """Boxes along a polyline plus discs at the joints (visual road surfaces / walls)."""
    links: list[str] = []
    collision = height_for_collision is not None
    th = height_for_collision if collision else thickness
    cz = th / 2.0 if collision else z
    for i, (a, b) in enumerate(zip(coords[:-1], coords[1:])):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        links.append(_box_link(f"{name}_seg{i}", (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, cz, length, width, th, yaw,
                               rgba, collision))
    if not collision:
        for i, (x, y) in enumerate(coords):
            links.append(f"<link name='{name}_joint{i}'><pose>{x:.3f} {y:.3f} {z + 0.001:.3f} 0 0 0</pose>"
                         f"<visual name='v'><geometry><cylinder><radius>{width / 2:.3f}</radius><length>{thickness:.3f}</length>"
                         f"</cylinder></geometry>{_material(rgba)}</visual></link>")
    return links


def layout_to_sdf_models(layout: CampusLayout) -> str:
    """Return SDF ``<model>`` elements for every layout feature."""
    out: list[str] = []
    bi = 0
    for f in layout.features:
        mname = _safe(f"{f.kind}_{f.name}")
        links: list[str] = []
        if f.kind in ("road", "footpath") and f.geometry_type == "LineString":
            z = 0.010 if f.kind == "road" else 0.030
            links = _strip_links(mname, f.coords, float(f.props["width"]), z, 0.02, _COLOURS[f.kind])
        elif f.kind in ("drivable_area", "landmark_area", "footpath") and f.geometry_type == "Polygon":
            z = {"drivable_area": 0.012, "landmark_area": 0.014, "footpath": 0.030}[f.kind]
            if _is_rectangle(f.coords):
                cx, cy, sx, sy, yaw = _rect_params(f.coords)
                links = [_box_link(mname, cx, cy, z, sx, sy, 0.02, yaw, _COLOURS[f.kind], False)]
            else:
                links = [_polyline_link(mname, f.coords, z - 0.01, 0.02, _COLOURS[f.kind], False)]
        elif f.kind == "building":
            h = float(f.props.get("height", 10.0))
            rgba = f.props.get("colour") or _BUILDING_PALETTE[bi % len(_BUILDING_PALETTE)]
            bi += 1
            if _is_rectangle(f.coords):
                cx, cy, sx, sy, yaw = _rect_params(f.coords)
                links = [_box_link(mname, cx, cy, h / 2, sx, sy, h, yaw, rgba, True)]
            else:
                links = [_polyline_link(mname, f.coords, 0.0, h, rgba, True)]
        elif f.kind == "wall":
            links = _strip_links(mname, f.coords, float(f.props.get("width", 0.4)), 0.0, 0.0,
                                 _COLOURS["hedge" if f.props.get("style") == "hedge" else "wall"],
                                 height_for_collision=float(f.props.get("height", 2.0)))
        elif f.kind == "tree":
            x, y = f.coords
            r = float(f.props.get("radius", 0.3))
            cr = float(f.props.get("canopy_radius", 2.0))
            th = float(f.props.get("height", 3.0))
            links = [
                f"<link name='{mname}_trunk'><pose>{x:.3f} {y:.3f} {th / 2:.3f} 0 0 0</pose>"
                f"<collision name='c'><geometry><cylinder><radius>{r}</radius><length>{th}</length></cylinder></geometry></collision>"
                f"<visual name='v'><geometry><cylinder><radius>{r}</radius><length>{th}</length></cylinder></geometry>"
                f"{_material(_COLOURS['trunk'])}</visual></link>",
                f"<link name='{mname}_canopy'><pose>{x:.3f} {y:.3f} {th + cr * 0.6:.3f} 0 0 0</pose>"
                f"<visual name='v'><geometry><sphere><radius>{cr}</radius></sphere></geometry>"
                f"{_material(_COLOURS['canopy'])}</visual></link>",
            ]
        elif f.kind == "pole":
            x, y = f.coords
            r = float(f.props.get("radius", 0.12))
            h = float(f.props.get("height", 6.0))
            links = [f"<link name='{mname}'><pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>"
                     f"<collision name='c'><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>"
                     f"<visual name='v'><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>"
                     f"{_material(_COLOURS['pole'])}</visual></link>"]
        elif f.kind == "parked_vehicle":
            x, y = f.coords
            ln, wd, ht = (float(f.props.get(k, d)) for k, d in (("length", 4.2), ("width", 1.8), ("height", 1.5)))
            links = [_box_link(mname, x, y, ht / 2, ln, wd, ht, float(f.props.get("yaw", 0.0)),
                               _COLOURS["parked_vehicle"], True)]
        if links:
            out.append(f"<model name='{mname}'><static>true</static>{''.join(links)}</model>")
    return "\n".join(out)


def iter_waypoint_cells(grid: Grid, waypoints: Iterable[tuple[str, float, float]]):
    """Yield (name, row, col) for waypoints."""
    for name, x, y in waypoints:
        r, c = grid.world_to_cell(x, y)
        yield name, r, c
