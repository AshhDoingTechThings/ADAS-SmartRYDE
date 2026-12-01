"""Dynamic obstacle tracking: LiDAR geometry + camera semantics (pure numpy, no ROS).

Pipeline per LiDAR scan
  1. scan points (base_footprint) -> map frame with the localisation pose
  2. remove returns that belong to the static map (dilated occupancy grid) or lie outside the ROI
  3. Euclidean clustering of consecutive returns
  4. greedy nearest-neighbour association to constant-velocity Kalman tracks (gated)
  5. motion classification, tracking confidence, prediction with a growing uncertainty disc

Camera detections (YOLOv8 train4 and, in simulation only, the Gazebo semantic camera) are
associated with LiDAR tracks by projecting the track's ground contact point into the image with
the ground-plane homography (calibration/ground_homography.py record). The projection is used
ONLY when the calibration record is accepted (``CalibrationRecord.valid``).

Conservative rules (design intent, see docs/OBSTACLE_TRACKING.md)
  * A LiDAR object without camera confirmation is UNKNOWN and ``person_possible`` - absence of a
    camera detection never makes an object "not a person".
  * A camera PERSON detection without a LiDAR match creates a camera-only track with a large
    position uncertainty (one sensor missing an object never deletes it).
  * Source disagreement (static class but measured motion, person label on a large cluster, ...)
    sets ``sensor_conflict`` and keeps ``person_possible`` true.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

PERSON, VEHICLE, STATIC, UNKNOWN = "PERSON", "VEHICLE", "STATIC_OBSTACLE", "UNKNOWN"

# Camera class names (YOLO train4 names; the simulated semantic camera is mapped onto the same names)
DEFAULT_CLASS_MAP = {
    "OBSTACLE-PERSON": PERSON,
    "OBSTACLE-VEHICLE": VEHICLE,
    "BARRIERS": STATIC,
}


# --------------------------------------------------------------------------- configuration
@dataclass
class TrackerConfig:
    cluster_gap: float = 0.35            # m, max distance between consecutive returns of one cluster
    cluster_min_points: int = 2
    roi_range: float = 12.0              # m from the LiDAR
    static_margin: float = 0.30          # m dilation of the static occupancy map
    gate: float = 1.2                    # m association gate (plus speed * dt)
    confirm_hits: int = 3                # observations before a track is published
    max_coast: float = 1.5               # s without observation before deletion
    accel_noise: float = 1.0             # m/s^2 process noise (pedestrian-scale manoeuvres)
    meas_noise: float = 0.08             # m base measurement noise
    stationary_speed: float = 0.20       # m/s below this the track is STATIONARY
    stationary_speed_large: float = 0.50 # m/s same for large objects (outline/centroid drift while passing)
    erratic_heading_rate: float = 1.2    # rad/s mean |heading change| over the history -> ERRATIC
    history_s: float = 2.0
    prediction_horizon: float = 8.0      # s
    prediction_dt: float = 0.5           # s
    person_speed_uncertainty: float = 0.30   # m/s growth of a person's occupancy disc
    person_growth_cap: float = 0.60      # m: max growth of a person's occupancy disc
    object_growth_cap: float = 0.30      # m: same for non-person objects
    class_decay_s: float = 60.0          # s half-life of class evidence while in view and unconfirmed
    class_min_evidence: float = 0.45     # evidence needed to commit to a class
    person_max_extent: float = 1.2       # m: larger clusters labelled PERSON raise a conflict (group?)
    fragment_merge_distance: float = 0.5 # m: a cluster this close to a large tracked object's outline is a fragment
    conflict_motion_time: float = 1.0    # s of continuous motion before "static label but moving" is a conflict
    rigid_motion_shift: float = 0.3      # m point-set translation over ~1 s that marks a genuinely moving object
    moving_latch_speed: float = 0.4      # m/s with a stable outline for 3 updates -> genuinely moving
    moving_latch_time: float = 3.0       # s a genuinely moving object is kept moving through outline changes
    camera_only_max_range: float = 15.0  # m
    camera_only_std_frac: float = 0.30   # position std of camera-only tracks as a fraction of range
    camera_u_tolerance: float = 25.0     # px around the box edges
    camera_range_tolerance: float = 0.30 # relative range error tolerated on the foot row


@dataclass
class CalibrationRecord:
    """Ground homography accepted (or not) for camera-LiDAR association."""

    H: Optional[np.ndarray] = None       # pixel -> ground (base_footprint, x fwd, y left)
    image_size: tuple[int, int] = (0, 0)
    status: str = "MISSING"
    valid: bool = False
    reason: str = "no calibration record"

    @property
    def H_inv(self) -> Optional[np.ndarray]:
        return None if self.H is None else np.linalg.inv(self.H)


def load_calibration(path: str, accepted_statuses: list[str], image_size: Optional[tuple[int, int]] = None,
                     max_rms_m: float = 0.10) -> CalibrationRecord:
    """Read a calibration/ground_homography.py record and decide whether it may be used.

    Valid only when the file exists, the matrix is finite and invertible, the status begins with one
    of ``accepted_statuses``, the image size matches (when known) and a measured fit reports an RMS
    residual below ``max_rms_m``. Anything else -> invalid with an explicit reason.
    """
    import yaml

    rec = CalibrationRecord()
    p = Path(path) if path else None
    if p is None or not p.exists():
        rec.reason = f"calibration record not found: {path!r}"
        return rec
    try:
        d = yaml.safe_load(p.read_text())
        H = np.asarray(d["H_pixel_to_ground"], dtype=float)
        rec.status = str(d.get("status", "UNKNOWN"))
        rec.image_size = (int(d["image_size"][0]), int(d["image_size"][1]))
    except Exception as exc:  # malformed -> invalid, never a crash
        rec.reason = f"unreadable calibration record: {exc!r}"
        return rec
    if H.shape != (3, 3) or not np.all(np.isfinite(H)) or abs(np.linalg.det(H)) < 1e-12:
        rec.reason = "homography is not a finite invertible 3x3 matrix"
        return rec
    rec.H = H
    if not any(rec.status.upper().startswith(s.upper()) for s in accepted_statuses):
        rec.reason = f"status {rec.status!r} not in accepted {accepted_statuses}"
        return rec
    if image_size is not None and tuple(image_size) != rec.image_size:
        rec.reason = f"image size {image_size} differs from calibrated {rec.image_size}"
        return rec
    rms = d.get("fit", {}).get("rms_m") if isinstance(d.get("fit"), dict) else d.get("rms_m")
    if rms is not None and float(rms) > max_rms_m:
        rec.reason = f"fit RMS {float(rms):.3f} m above {max_rms_m} m"
        return rec
    rec.valid = True
    rec.reason = "accepted"
    return rec


def ground_to_pixel(H_inv: np.ndarray, xy: np.ndarray) -> np.ndarray:
    """Project ground points (N x 2, base_footprint) to pixels; rows behind the camera -> NaN."""
    xy = np.atleast_2d(np.asarray(xy, dtype=float))
    pts = np.column_stack([xy, np.ones(len(xy))]) @ H_inv.T
    out = pts[:, :2] / pts[:, 2:3]
    out[pts[:, 2] <= 1e-9] = np.nan
    return out


def pixel_to_ground(H: np.ndarray, uv: np.ndarray) -> np.ndarray:
    uv = np.atleast_2d(np.asarray(uv, dtype=float))
    pts = np.column_stack([uv, np.ones(len(uv))]) @ H.T
    out = pts[:, :2] / pts[:, 2:3]
    out[pts[:, 2] <= 1e-9] = np.nan
    return out


# --------------------------------------------------------------------------- static map
def read_pgm(path: Path) -> np.ndarray:
    """Binary PGM (P5) -> uint8 array (row 0 = top of the image)."""
    data = Path(path).read_bytes()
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


class StaticMapFilter:
    """Removes LiDAR returns explained by the static occupancy map (walls, hedges, buildings)."""

    def __init__(self, occupied: np.ndarray, resolution: float, origin: tuple[float, float], margin: float):
        self.res = float(resolution)
        self.ox, self.oy = float(origin[0]), float(origin[1])
        k = max(int(math.ceil(margin / self.res)), 0)
        occ = occupied.astype(bool)
        if k > 0:  # square dilation by k cells (separable max filter)
            pad = np.pad(occ, k)
            acc = np.zeros_like(pad)
            for d in range(-k, k + 1):
                acc |= np.roll(pad, d, axis=0)
            acc2 = np.zeros_like(acc)
            for d in range(-k, k + 1):
                acc2 |= np.roll(acc, d, axis=1)
            occ = acc2[k:-k, k:-k]
        self.occ = occ          # row 0 = y origin (bottom), i.e. already flipped

    @classmethod
    def from_map_yaml(cls, yaml_path: str, margin: float) -> "StaticMapFilter":
        import yaml

        y = yaml.safe_load(Path(yaml_path).read_text())
        img = read_pgm(Path(yaml_path).parent / y["image"])[::-1, :]
        occ_thresh = float(y.get("occupied_thresh", 0.65))
        p_occ = (255.0 - img.astype(float)) / 255.0 if not int(y.get("negate", 0)) else img.astype(float) / 255.0
        return cls(p_occ > occ_thresh, float(y["resolution"]), (y["origin"][0], y["origin"][1]), margin)

    def is_static(self, xy: np.ndarray) -> np.ndarray:
        if xy.size == 0:
            return np.zeros(0, dtype=bool)
        c = ((xy[:, 0] - self.ox) / self.res).astype(int)
        r = ((xy[:, 1] - self.oy) / self.res).astype(int)
        inside = (r >= 0) & (r < self.occ.shape[0]) & (c >= 0) & (c < self.occ.shape[1])
        out = np.ones(len(xy), dtype=bool)          # outside the map -> treat as background
        out[inside] = self.occ[r[inside], c[inside]]
        return out


# --------------------------------------------------------------------------- clustering
def cluster_points(points: np.ndarray, gap: float, min_points: int) -> list[np.ndarray]:
    """Split ordered scan points into clusters where consecutive returns are farther than ``gap``."""
    if len(points) == 0:
        return []
    d = np.hypot(np.diff(points[:, 0]), np.diff(points[:, 1]))
    breaks = np.nonzero(d > gap)[0] + 1
    raw = [c for c in np.split(points, breaks) if len(c) >= min_points]
    return merge_collinear(raw)


def _line_residual(pts: np.ndarray) -> float:
    """Max perpendicular distance of ``pts`` from their principal (PCA) line."""
    if len(pts) < 3:
        return 0.0
    c = pts - pts.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    return float(np.max(np.abs(c @ vt[1])))


def merge_collinear(clusters: list[np.ndarray], max_gap: float = 1.0, max_residual: float = 0.12,
                    min_len: float = 0.08) -> list[np.ndarray]:
    """Re-join scan-adjacent pieces of one straight surface (a wall or barrier seen at grazing incidence,
    where consecutive returns spread far apart). A round object (a person) does not fit the line."""
    out: list[np.ndarray] = []
    for c in clusters:
        if out:
            prev = out[-1]
            gap = float(np.hypot(*(c[0] - prev[-1])))
            span_prev = float(np.hypot(*(prev[-1] - prev[0])))
            span_c = float(np.hypot(*(c[-1] - c[0])))
            if gap <= max_gap and span_prev >= min_len and span_c >= min_len and \
                    _line_residual(np.vstack([prev, c])) <= max_residual:
                out[-1] = np.vstack([prev, c])
                continue
        out.append(c)
    return out


def convex_hull(points: np.ndarray) -> np.ndarray:
    """Monotone-chain convex hull (returns K x 2, counter-clockwise); degenerate inputs returned as-is."""
    pts = np.unique(np.round(points, 4), axis=0)
    if len(pts) < 3:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def _net_speed(pos_hist: list, now: float, min_span: float = 1.2) -> float:
    """Net displacement speed over the recent history: mean position of the first third versus the last third
    (averages out centroid jitter; a translating object keeps its full speed). 0 when the span is too short."""
    if len(pos_hist) < 6 or pos_hist[-1][0] - pos_hist[0][0] < min_span:
        return 0.0
    n = max(len(pos_hist) // 3, 2)
    a, b = np.array(pos_hist[:n]), np.array(pos_hist[-n:])
    dt = float(b[:, 0].mean() - a[:, 0].mean())
    return float(np.hypot(b[:, 1].mean() - a[:, 1].mean(), b[:, 2].mean() - a[:, 2].mean()) / max(dt, 1e-3))


def _rigid_shift(hist: list, pts: np.ndarray, now: float, min_age: float = 0.8) -> float:
    """Displacement of a cluster's points against the same track ~1 s earlier (30th percentile of the nearest-
    neighbour distances, the smaller of both directions). A static object whose visible outline grows or shrinks
    keeps one direction near zero; a translating (moving) object shows the shift in both directions."""
    old = [h for h in hist if now - h[0] >= min_age]
    if not old or len(pts) == 0:
        return 0.0
    q = old[-1][1]
    if len(q) == 0:
        return 0.0
    d = np.hypot(pts[:, None, 0] - q[None, :, 0], pts[:, None, 1] - q[None, :, 1])
    fwd = float(np.percentile(d.min(axis=1), 30))
    bwd = float(np.percentile(d.min(axis=0), 30))
    return min(fwd, bwd)


def _continues_an_edge(hull: np.ndarray, pts: np.ndarray, max_perp: float = 0.2, max_beyond: float = 1.2) -> bool:
    """Do ``pts`` lie on the continuation of one edge of ``hull`` (within ``max_perp`` of the line, at most
    ``max_beyond`` past the edge's ends)? Distinguishes a split-off piece of a wall/car side from an object
    standing beside it."""
    n = len(hull)
    if n < 2:
        return False
    for i in range(n if n > 2 else 1):
        a, b = hull[i], hull[(i + 1) % n]
        d = b - a
        L = float(np.hypot(*d))
        if L < 0.3:
            continue
        u = d / L
        rel = pts - a
        along = rel @ u
        perp = np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0])
        if np.all(perp <= max_perp) and np.all((along >= -max_beyond) & (along <= L + max_beyond)):
            return True
    return False


@dataclass
class Cluster:
    points: np.ndarray       # map frame
    centroid: np.ndarray
    radius: float
    extent: float            # max distance between two points (observed size)

    @classmethod
    def from_points(cls, pts: np.ndarray) -> "Cluster":
        c = pts.mean(axis=0)
        r = float(np.max(np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]))) if len(pts) else 0.0
        hull = convex_hull(pts)
        if len(hull) >= 2:
            dd = hull[:, None, :] - hull[None, :, :]
            ext = float(np.sqrt((dd ** 2).sum(-1)).max())
        else:
            ext = 0.0
        return cls(pts, c, r, ext)


# --------------------------------------------------------------------------- tracks
@dataclass
class CameraObservation:
    source: str              # CAMERA_YOLO | CAMERA_SIM_SEMANTIC
    cls: str                 # PERSON | VEHICLE | STATIC_OBSTACLE
    score: float
    u1: float
    v1: float
    u2: float
    v2: float
    stamp: float


@dataclass
class Track:
    id: int
    x: np.ndarray                    # [x, y, vx, vy]
    P: np.ndarray
    created: float
    last_update: float
    last_predict: float
    radius: float = 0.25
    extent: float = 0.5
    hull: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    hits: int = 1
    misses: int = 0
    camera_only: bool = False
    evidence: dict[str, float] = field(default_factory=dict)   # class -> decayed evidence
    evidence_stamp: float = 0.0
    sources: set[str] = field(default_factory=set)
    last_camera: float = -1e9
    persons_in_box_max: int = 0
    vel_hist: list[tuple[float, float, float]] = field(default_factory=list)   # t, vx, vy
    stationary_since: Optional[float] = None
    observed: list[float] = field(default_factory=list)      # stamps of hits (for detection confidence)
    conflict_latched: str = ""        # first conflict seen on this track (kept for the track's lifetime)
    max_extent: float = 0.0           # largest observed size (a large object stays large when seen in pieces)
    moving_since: Optional[float] = None   # start of the current continuous above-threshold motion
    pt_hist: list = field(default_factory=list)   # (stamp, points) of recent associated clusters (map frame)
    rigid_moving: bool = False        # the point set translates (a moving object), not just a changing outline
    stable_moving_count: int = 0      # consecutive updates moving with an unchanged outline
    pos_hist: list = field(default_factory=list)  # (stamp, x, y) of recent updates
    moving_latch_until: float = -1e9  # a genuinely moving object keeps moving (no outline resets) until then
    prev_hull: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))   # outline before this scan

    @property
    def pos(self) -> np.ndarray:
        return self.x[:2]

    @property
    def vel(self) -> np.ndarray:
        return self.x[2:]


@dataclass
class TrackOutput:
    """Everything published for one confirmed track (converted to adas_interfaces/TrackedObstacle)."""

    id: int
    semantic_class: str
    class_source: str
    class_confidence: float
    person_possible: bool
    camera_confirmed: bool
    sensor_conflict: bool
    conflict_reason: str
    position: tuple[float, float]
    velocity: tuple[float, float]
    speed: float
    radius: float
    extent: float
    hull: list[tuple[float, float]]
    distance: float
    bearing: float
    position_std: float
    velocity_std: float
    motion: str
    stationary_time: float
    detection_confidence: float
    tracking_confidence: float
    observations: int
    age: float
    last_observed: float
    prediction_dt: float
    predicted_positions: list[tuple[float, float]]
    predicted_radii: list[float]


class ObstacleTracker:
    """Multi-object tracker. Call :meth:`update_scan` per LiDAR scan and :meth:`add_camera` per camera frame."""

    def __init__(self, cfg: TrackerConfig | None = None, static_filter: Optional[StaticMapFilter] = None,
                 class_map: Optional[dict[str, str]] = None) -> None:
        self.cfg = cfg or TrackerConfig()
        self.static = static_filter
        self.class_map = dict(class_map or DEFAULT_CLASS_MAP)
        self.tracks: list[Track] = []
        self._next_id = 1
        self.last_scan_stamp: Optional[float] = None

    # ------------------------------------------------------------------ helpers
    def _new_track(self, c: np.ndarray, now: float, radius: float, extent: float, hull: np.ndarray,
                   pos_std: float = 0.15, camera_only: bool = False) -> Track:
        P = np.diag([pos_std ** 2, pos_std ** 2, 1.0, 1.0])
        t = Track(self._next_id, np.array([c[0], c[1], 0.0, 0.0]), P, now, now, now, radius, extent, hull,
                  camera_only=camera_only)
        t.max_extent = extent
        t.observed.append(now)
        self._next_id += 1
        self.tracks.append(t)
        return t

    def _predict(self, t: Track, now: float) -> None:
        dt = max(now - t.last_predict, 0.0)
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.cfg.accel_noise ** 2
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        t.x = F @ t.x
        t.P = F @ t.P @ F.T + G @ G.T * q
        t.last_predict = now

    def _update(self, t: Track, z: np.ndarray, r_std: float, now: float) -> None:
        Hm = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
        R = np.eye(2) * r_std ** 2
        y = z - Hm @ t.x
        S = Hm @ t.P @ Hm.T + R
        K = t.P @ Hm.T @ np.linalg.inv(S)
        t.x = t.x + K @ y
        t.P = (np.eye(4) - K @ Hm) @ t.P
        t.last_update = now
        t.hits += 1
        t.misses = 0
        t.observed.append(now)
        t.observed = [s for s in t.observed if now - s <= 2.0]
        t.vel_hist.append((now, float(t.x[2]), float(t.x[3])))
        t.vel_hist = [v for v in t.vel_hist if now - v[0] <= self.cfg.history_s]

    # ------------------------------------------------------------------ LiDAR
    def update_scan(self, points_map: np.ndarray, sensor_xy: tuple[float, float], now: float) -> list[Cluster]:
        """Process one scan already transformed to the map frame (points in scan order)."""
        cfg = self.cfg
        self.last_scan_stamp = now
        pts = np.asarray(points_map, dtype=float).reshape(-1, 2)
        if len(pts):
            rng = np.hypot(pts[:, 0] - sensor_xy[0], pts[:, 1] - sensor_xy[1])
            keep = rng <= cfg.roi_range
            if self.static is not None:
                keep &= ~self.static.is_static(pts)
            pts = pts[keep]
        clusters = [Cluster.from_points(c) for c in cluster_points(pts, cfg.cluster_gap, cfg.cluster_min_points)]
        # A LiDAR only sees the facing arc of a round object: the centroid of the visible points lies
        # ~0.8 r in front of the true centre and slides as the viewing angle changes (a passing vehicle
        # would see a static person "move"). Push small clusters back along the sensor ray.
        for c in clusters:
            if c.extent <= cfg.person_max_extent:
                ray = c.centroid - np.asarray(sensor_xy, dtype=float)
                n = float(np.hypot(*ray))
                if n > 1e-6:
                    c.centroid = c.centroid + ray / n * 0.8 * max(c.extent / 2.0, 0.1)

        for t in self.tracks:
            self._predict(t, now)
        # greedy association, closest pairs first
        pairs = []
        for i, t in enumerate(self.tracks):
            spd = float(np.hypot(*t.vel))
            g = cfg.gate + spd * 0.5 + (1.5 if t.camera_only else 0.0)
            for j, c in enumerate(clusters):
                d = float(np.hypot(*(c.centroid - t.pos)))
                if d <= g + 0.5 * c.radius:
                    pairs.append((d, i, j))
        used_t, used_c = set(), set()
        for d, i, j in sorted(pairs):
            if i in used_t or j in used_c:
                continue
            used_t.add(i)
            used_c.add(j)
            t, c = self.tracks[i], clusters[j]
            r_std = cfg.meas_noise + 0.05 * min(c.extent, 3.0)
            if t.camera_only:   # first LiDAR confirmation of a camera-only track: snap to geometry
                t.x[:2] = c.centroid
                t.P[:2, :2] = np.eye(2) * r_std ** 2
                t.camera_only = False
            large = max(c.extent, t.extent) > cfg.person_max_extent
            shape_changed = abs(c.extent - t.extent) > (0.10 if large else 0.25)
            t.rigid_moving = _rigid_shift(t.pt_hist, c.points, now) > cfg.rigid_motion_shift
            t.pt_hist.append((now, c.points))
            t.pt_hist = [h for h in t.pt_hist if now - h[0] <= 1.6]
            self._update(t, c.centroid, r_std, now)
            # A vehicle sliding past the sensor shows only its side (no point displacement along the surface,
            # aperture problem) and an ever-changing outline. Clear motion observed with a STABLE outline, or
            # rigid translation, latches "moving" for a few seconds so outline changes do not zero its velocity.
            spd_now = float(np.hypot(*t.vel))
            t.pos_hist.append((now, float(t.x[0]), float(t.x[1])))
            t.pos_hist = [h for h in t.pos_hist if now - h[0] <= 1.6]
            if not shape_changed and spd_now > cfg.moving_latch_speed and \
                    _net_speed(t.pos_hist, now) >= cfg.moving_latch_speed:
                t.stable_moving_count += 1
            elif not shape_changed:
                t.stable_moving_count = 0
            if t.rigid_moving or t.stable_moving_count >= 3:
                t.moving_latch_until = now + cfg.moving_latch_time
            if shape_changed and now > t.moving_latch_until:
                # more (or less) of the object became visible: the centroid jump is not motion
                t.x[2:] = 0.0
                t.P[2:, 2:] = np.eye(2) * 1.0
                t.vel_hist.clear()
            t.prev_hull = t.hull
            t.radius, t.extent, t.hull = c.radius, c.extent, convex_hull(c.points)
            t.max_extent = max(t.max_extent, c.extent)
        for j, c in enumerate(clusters):
            if j in used_c:
                continue
            # A fragment of an object that is already tracked (a car side or barrier end split at grazing
            # incidence) joins that track's outline instead of becoming a new, unclassified track.
            host = None
            for t in self.tracks:
                if not len(t.hull) or t.last_update != now or t.max_extent <= cfg.person_max_extent:
                    continue
                outline = convex_hull(np.vstack([t.hull, t.prev_hull])) if len(t.prev_hull) else t.hull
                d = np.min(np.hypot(c.points[:, None, 0] - outline[None, :, 0], c.points[:, None, 1] - outline[None, :, 1]))
                if d < cfg.fragment_merge_distance and _continues_an_edge(outline, c.points):
                    host = t
                    break
            if host is not None:
                host.hull = convex_hull(np.vstack([host.hull, c.points]))
                continue
            self._new_track(c.centroid, now, c.radius, c.extent, convex_hull(c.points),
                            pos_std=cfg.meas_noise + 0.05 * min(c.extent, 3.0))
        for i, t in enumerate(self.tracks):
            if i not in used_t:
                t.misses += 1
        # delete stale tracks (camera-only tracks may be refreshed by the camera)
        # LiDAR tracks are kept alive by LiDAR only (camera evidence must not let a lost track coast away);
        # camera-only tracks by the camera
        self.tracks = [t for t in self.tracks
                       if now - (max(t.last_update, t.last_camera) if t.camera_only else t.last_update) <= cfg.max_coast]
        self._update_motion_state(now)
        return clusters

    def _stationary_limit(self, t: Track) -> float:
        large = t.max_extent > self.cfg.person_max_extent and not t.rigid_moving and \
            t.last_update > t.moving_latch_until
        base = self.cfg.stationary_speed_large if large else self.cfg.stationary_speed
        return base * (1.5 if t.stationary_since is not None else 1.0)

    def _update_motion_state(self, now: float) -> None:
        for t in self.tracks:
            spd = float(np.hypot(*t.vel))
            # hysteresis: a stationary track must exceed 1.5x the threshold to count as moving again
            limit = self._stationary_limit(t)
            if spd < limit:
                if t.stationary_since is None:
                    t.stationary_since = now
                t.moving_since = None
            else:
                t.stationary_since = None
                if t.moving_since is None:
                    t.moving_since = now

    # ------------------------------------------------------------------ camera
    def add_camera(self, observations: list[CameraObservation], calib: CalibrationRecord,
                   ego: tuple[float, float, float], image_h: int, now: float, image_w: int = 640) -> dict[str, int]:
        """Associate camera boxes with tracks through the ground homography (only if ``calib.valid``)."""
        stats = {"associated": 0, "camera_only": 0, "ignored": 0, "rej_behind": 0, "rej_u": 0, "rej_row": 0}
        if not calib.valid or calib.H is None:
            stats["ignored"] = len(observations)
            return stats
        H_inv = calib.H_inv
        ex, ey, eyaw = ego
        c, s = math.cos(eyaw), math.sin(eyaw)
        cand = [t for t in self.tracks]

        def to_rel(xy: np.ndarray) -> np.ndarray:
            return np.column_stack([(xy[:, 0] - ex) * c + (xy[:, 1] - ey) * s, -(xy[:, 0] - ex) * s + (xy[:, 1] - ey) * c])

        # per track: projected horizontal span of its hull (extended objects such as a barrier can be partly out
        # of frame, so the centroid alone is not enough) and the nearest point for the foot-row range check
        spans: list[Optional[tuple[float, float, np.ndarray, float]]] = []
        for t in cand:
            pts = t.hull if len(t.hull) else t.pos[None, :]
            rel = to_rel(np.vstack([pts, t.pos[None, :]]))
            rel = rel[(rel[:, 0] > 0.2) & (np.hypot(rel[:, 0], rel[:, 1]) < 30.0)]
            if len(rel) == 0:
                spans.append(None)
                continue
            uv = ground_to_pixel(H_inv, rel)
            ok = np.all(np.isfinite(uv), axis=1)
            if not np.any(ok):
                spans.append(None)
                continue
            near = rel[np.argmin(np.hypot(rel[:, 0], rel[:, 1]))]
            spans.append((float(np.min(uv[ok, 0])), float(np.max(uv[ok, 0])), near,
                          float(ground_to_pixel(H_inv, rel[ok].mean(axis=0)[None, :])[0, 0])))
        per_track_persons: dict[int, int] = {}
        for ob in observations:
            best, best_du = None, math.inf
            inside: list[Track] = []
            for k, t in enumerate(cand):
                sp = spans[k]
                if sp is None:
                    stats["rej_behind"] += 1
                    continue
                u_lo, u_hi, near, u_mid = sp
                tol = self.cfg.camera_u_tolerance
                if u_hi < ob.u1 - tol or u_lo > ob.u2 + tol:          # projected span does not overlap the box
                    stats["rej_u"] += 1
                    continue
                # foot row check only when the box bottom is not clipped by the image border
                if ob.v2 < image_h - 3:
                    rng = float(np.hypot(*near))
                    lo_pt = near * max(1.0 - self.cfg.camera_range_tolerance, 0.1)
                    hi_pt = near * (1.0 + self.cfg.camera_range_tolerance)
                    vv = ground_to_pixel(H_inv, np.vstack([lo_pt, hi_pt]))[:, 1]
                    lo, hi = np.nanmin(vv) - 6.0, np.nanmax(vv) + 6.0
                    if not np.isfinite(lo) or not (lo <= ob.v2 <= hi) or rng > 40.0:
                        stats["rej_row"] += 1
                        continue
                inside.append(t)
                du = abs(u_mid - 0.5 * (ob.u1 + ob.u2))
                if du < best_du:
                    best, best_du = t, du
            if best is not None:
                # every LiDAR cluster that projects into the box at a consistent range is the same object
                # (a car side split at grazing incidence, a person's two legs) -> all get the evidence
                for t in inside:
                    # a person box labels person-sized clusters only (legs, people side by side) - never the
                    # barrier or car the person stands next to; vehicle/barrier boxes label every consistent cluster
                    if ob.cls == PERSON and t is not best and t.max_extent > self.cfg.person_max_extent:
                        continue
                    self._add_evidence(t, ob, now)
                if ob.cls == PERSON:
                    per_track_persons[best.id] = per_track_persons.get(best.id, 0) + 1
                stats["associated"] += 1
            elif ob.cls == PERSON and ob.v2 < image_h - 3:
                # camera-only person: never ignore it because the LiDAR did not see it
                g = pixel_to_ground(calib.H, [[0.5 * (ob.u1 + ob.u2), ob.v2]])[0]
                if np.all(np.isfinite(g)) and 0.0 < g[0] and float(np.hypot(*g)) <= self.cfg.camera_only_max_range:
                    mx, my = ex + g[0] * c - g[1] * s, ey + g[0] * s + g[1] * c
                    # A LiDAR track within the monocular range uncertainty is the same object: give it the
                    # evidence instead of creating a duplicate person (a duplicate would look like a group).
                    # Monocular error is mostly along the range: tight bearing gate, loose range gate.
                    g_rng, g_brg = float(np.hypot(*g)), math.atan2(g[1], g[0])
                    lidar_near = []
                    for t in self.tracks:
                        if t.camera_only:
                            continue
                        rx = (t.pos[0] - ex) * c + (t.pos[1] - ey) * s
                        ry = -(t.pos[0] - ex) * s + (t.pos[1] - ey) * c
                        if rx <= 0.0:
                            continue
                        d_brg = abs((math.atan2(ry, rx) - g_brg + math.pi) % (2 * math.pi) - math.pi)
                        d_rng = abs(math.hypot(rx, ry) - g_rng)
                        if d_brg <= 0.08 and d_rng <= max(1.0, 2.0 * self.cfg.camera_only_std_frac * g_rng):
                            lidar_near.append((d_brg, t))
                    if lidar_near:
                        t = min(lidar_near, key=lambda q: q[0])[1]
                        self._add_evidence(t, ob, now)
                        per_track_persons[t.id] = per_track_persons.get(t.id, 0) + 1
                        stats["associated"] += 1
                        continue
                    near = [t for t in self.tracks if t.camera_only and np.hypot(t.pos[0] - mx, t.pos[1] - my) < 2.0]
                    std = self.cfg.camera_only_std_frac * float(np.hypot(*g))
                    if near:
                        t = near[0]
                        self._predict(t, now)
                        self._update(t, np.array([mx, my]), std, now)
                    else:
                        t = self._new_track(np.array([mx, my]), now, 0.3, 0.6, np.zeros((0, 2)), pos_std=std,
                                            camera_only=True)
                    self._add_evidence(t, ob, now)
                    stats["camera_only"] += 1
                else:
                    stats["ignored"] += 1
            else:
                stats["ignored"] += 1
        for t in self.tracks:
            if t.id in per_track_persons:
                t.persons_in_box_max = max(t.persons_in_box_max, per_track_persons[t.id])
        # Object permanence: class evidence decays only while the object is in the camera's view and no box
        # confirms it. Out of view (beside the cart, behind it) a confirmed class is kept.
        confirmed = {id(t) for t in self.tracks if t.last_camera == now}
        for k, t in enumerate(cand):
            sp = spans[k]
            in_view = sp is not None and sp[1] >= 0.0 and sp[0] <= image_w
            if in_view and id(t) not in confirmed:
                self._decay(t, now)
            else:
                t.evidence_stamp = now
        return stats

    def _decay(self, t: Track, now: float) -> None:
        dt = max(now - t.evidence_stamp, 0.0)
        f = 0.5 ** (dt / self.cfg.class_decay_s)
        for k in t.evidence:
            t.evidence[k] *= f
        t.evidence_stamp = now

    def _add_evidence(self, t: Track, ob: CameraObservation, now: float) -> None:
        self._decay(t, now)
        e = t.evidence.get(ob.cls, 0.0)
        t.evidence[ob.cls] = e + (1.0 - e) * float(np.clip(ob.score, 0.0, 1.0)) * 0.6
        t.sources.add(ob.source)
        t.last_camera = now

    # ------------------------------------------------------------------ output
    def classify(self, t: Track, motion: str, spd: float, now: float) -> tuple[str, float, bool, bool, str]:
        """Returns (class, confidence, person_possible, conflict, conflict_reason)."""
        ev = dict(t.evidence)
        conflicts: list[str] = []
        cls, conf = UNKNOWN, 0.0
        if ev:
            best = max(ev, key=lambda k: ev[k])
            if ev[best] >= self.cfg.class_min_evidence:
                cls, conf = best, float(ev[best])
            others = [k for k, v in ev.items() if k != best and v >= self.cfg.class_min_evidence]
            if others:
                conflicts.append(f"camera classes disagree ({best} vs {','.join(others)})")
        # sustained motion that also covers distance (velocity jitter of a sparse static piece does not)
        sustained = t.moving_since is not None and now - t.moving_since >= self.cfg.conflict_motion_time \
            and _net_speed(t.pos_hist, now) >= 0.3
        if cls == STATIC and motion not in ("STATIONARY", "UNKNOWN") and t.max_extent <= self.cfg.person_max_extent \
                and sustained:
            # person-sized object labelled static but moving: possibly a mislabelled person
            conflicts.append(f"{cls} label but LiDAR motion {spd:.2f} m/s")
        if cls == PERSON and t.extent > self.cfg.person_max_extent and not t.camera_only:
            conflicts.append(f"PERSON label on a {t.extent:.1f} m cluster (possible group)")
        if t.persons_in_box_max >= 2:
            conflicts.append(f"{t.persons_in_box_max} person detections associated with one LiDAR cluster (group)")
        if ev.get(PERSON, 0.0) >= 0.2 and cls in (VEHICLE, STATIC):
            conflicts.append(f"PERSON evidence on an object classified {cls}")
        mature = now - t.created >= 2.0 and t.hits >= 6
        if conflicts and not t.conflict_latched and mature:
            t.conflict_latched = conflicts[0]
        elif not conflicts and t.conflict_latched:
            # disagreement increases uncertainty for good: a mislabelled moving object that stops is
            # still not trusted as "static"
            conflicts.append(f"earlier conflict: {t.conflict_latched}")
        conflict = bool(conflicts)
        person_possible = not (cls in (VEHICLE, STATIC) and conf >= 0.6 and not conflict)
        if conflict and cls != PERSON:
            conf = min(conf, 0.3)
        return cls, conf, person_possible, conflict, "; ".join(conflicts)

    def motion_of(self, t: Track, ego: tuple[float, float, float], now: float) -> tuple[str, float]:
        spd = float(np.hypot(*t.vel))
        if t.hits < self.cfg.confirm_hits or now - t.created < 0.5:
            return "UNKNOWN", spd
        if spd < self._stationary_limit(t):
            return "STATIONARY", spd
        # heading change rate over the velocity history
        hs = [(tt, math.atan2(vy, vx)) for tt, vx, vy in t.vel_hist if math.hypot(vx, vy) > 0.15]
        if len(hs) >= 3 and t.extent <= self.cfg.person_max_extent:
            rates = []
            for (t0, a0), (t1, a1) in zip(hs[:-1], hs[1:]):
                if t1 - t0 > 1e-3:
                    da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
                    rates.append(abs(da) / (t1 - t0))
            if rates and float(np.mean(rates)) > self.cfg.erratic_heading_rate:
                return "ERRATIC", spd
        ex, ey, eyaw = ego
        to_ego = np.array([ex - t.pos[0], ey - t.pos[1]])
        n = float(np.hypot(*to_ego))
        if n < 1e-6:
            return "UNKNOWN", spd
        along = float(np.dot(t.vel, to_ego / n))
        if along > 0.6 * spd:
            return "MOVING_TOWARDS", spd
        if along < -0.6 * spd:
            return "MOVING_AWAY", spd
        return "CROSSING", spd

    def outputs(self, ego: tuple[float, float, float], front_x: float, now: float) -> list[TrackOutput]:
        cfg = self.cfg
        ex, ey, eyaw = ego
        c, s = math.cos(eyaw), math.sin(eyaw)
        out: list[TrackOutput] = []
        for t in self.tracks:
            if t.hits < cfg.confirm_hits and not (t.camera_only and t.evidence.get(PERSON, 0) >= cfg.class_min_evidence):
                continue
            motion, spd = self.motion_of(t, ego, now)
            cls, conf, person_possible, conflict, why = self.classify(t, motion, spd, now)
            if t.camera_only:
                src = "CAMERA_ONLY"
            elif t.sources:
                src = "FUSED"
            else:
                src = "LIDAR_ONLY"
            pos_std = float(math.sqrt(max(t.P[0, 0], t.P[1, 1])))
            vel_std = float(math.sqrt(max(t.P[2, 2], t.P[3, 3])))
            # distance from the front bumper to the nearest observed point
            pts = t.hull if len(t.hull) else t.pos[None, :]
            rel = np.column_stack([(pts[:, 0] - ex) * c + (pts[:, 1] - ey) * s,
                                   -(pts[:, 0] - ex) * s + (pts[:, 1] - ey) * c])
            dist = float(np.min(np.hypot(np.maximum(rel[:, 0] - front_x, 0.0), rel[:, 1])))
            relc = ((t.pos[0] - ex) * c + (t.pos[1] - ey) * s, -(t.pos[0] - ex) * s + (t.pos[1] - ey) * c)
            bearing = math.atan2(relc[1], relc[0])
            # prediction
            is_person_like = person_possible or cls == PERSON
            growth_rate = max(vel_std, cfg.person_speed_uncertainty if is_person_like else 0.1)
            cap = cfg.person_growth_cap if is_person_like else cfg.object_growth_cap
            steps = int(round(cfg.prediction_horizon / cfg.prediction_dt))
            preds, radii = [], []
            v = t.vel if motion not in ("STATIONARY", "UNKNOWN") else np.zeros(2)
            for k in range(steps + 1):
                tt = k * cfg.prediction_dt
                p = t.pos + v * tt
                preds.append((float(p[0]), float(p[1])))
                radii.append(float(t.radius + 2.0 * pos_std + min(growth_rate * tt, cap)))
            det_conf = min(len(t.observed) / max(2.0 * 5.0, 1.0), 1.0)   # ~5 Hz LiDAR -> 10 obs in 2 s
            age = now - t.created
            trk_conf = float(np.clip(det_conf * min(age / 2.0, 1.0) * math.exp(-max(pos_std - 0.1, 0.0) / 0.3), 0, 1))
            stat_t = 0.0 if t.stationary_since is None or motion != "STATIONARY" else now - t.stationary_since
            out.append(TrackOutput(
                id=t.id, semantic_class=cls, class_source=src if cls != UNKNOWN else ("LIDAR_ONLY" if not t.camera_only else "CAMERA_ONLY"),
                class_confidence=conf, person_possible=person_possible,
                camera_confirmed=bool(t.sources) and now - t.last_camera < 10.0,
                sensor_conflict=conflict, conflict_reason=why,
                position=(float(t.pos[0]), float(t.pos[1])), velocity=(float(t.vel[0]), float(t.vel[1])),
                speed=spd, radius=float(t.radius), extent=float(t.extent),
                hull=[(float(x), float(y)) for x, y in t.hull], distance=dist, bearing=bearing,
                position_std=pos_std, velocity_std=vel_std, motion=motion, stationary_time=stat_t,
                detection_confidence=float(det_conf), tracking_confidence=trk_conf, observations=t.hits, age=age,
                last_observed=max(t.last_update, t.last_camera), prediction_dt=cfg.prediction_dt,
                predicted_positions=preds, predicted_radii=radii))
        return out


def scan_to_base(ranges: np.ndarray, angle_min: float, angle_increment: float, range_min: float, range_max: float,
                 mount: tuple[float, float, float]) -> np.ndarray:
    """Planar LaserScan -> N x 2 points in base_footprint (scan order kept for clustering)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok] + mount[2]
    return np.column_stack((mount[0] + r * np.cos(a), mount[1] + r * np.sin(a)))


def base_to_map(points: np.ndarray, ego: tuple[float, float, float]) -> np.ndarray:
    ex, ey, eyaw = ego
    c, s = math.cos(eyaw), math.sin(eyaw)
    if len(points) == 0:
        return np.zeros((0, 2))
    return np.column_stack((ex + points[:, 0] * c - points[:, 1] * s, ey + points[:, 0] * s + points[:, 1] * c))
