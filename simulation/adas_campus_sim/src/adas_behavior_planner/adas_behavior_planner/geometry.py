"""Planar geometry for swept-footprint evaluation (numpy only).

Frames: every pose is (x, y, yaw) in the map frame for the rear-axle centre (base_footprint).
The footprint is the rectangle [-rear, front] x [-half_width, half_width] in the vehicle frame,
optionally padded.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Footprint:
    front: float = 2.10          # base_footprint -> front of the footprint polygon [m]
    rear: float = 0.40           # base_footprint -> rear [m]
    half_width: float = 0.65
    padding: float = 0.05

    @property
    def hw(self) -> float:
        return self.half_width + self.padding

    @property
    def xf(self) -> float:
        return self.front + self.padding

    @property
    def xr(self) -> float:
        return self.rear + self.padding

    def outline(self, n_side: int = 4) -> np.ndarray:
        """Perimeter sample points in the vehicle frame (corners + edge points)."""
        xs = np.linspace(-self.xr, self.xf, n_side + 2)
        ys = np.linspace(-self.hw, self.hw, max(n_side // 2, 1) + 2)
        top = np.column_stack([xs, np.full_like(xs, self.hw)])
        bot = np.column_stack([xs, np.full_like(xs, -self.hw)])
        front = np.column_stack([np.full_like(ys, self.xf), ys])
        back = np.column_stack([np.full_like(ys, -self.xr), ys])
        return np.unique(np.round(np.vstack([top, bot, front, back]), 6), axis=0)


def path_length(path: np.ndarray) -> float:
    if len(path) < 2:
        return 0.0
    return float(np.sum(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))))


def cumulative_s(path: np.ndarray) -> np.ndarray:
    if len(path) == 0:
        return np.zeros(0)
    d = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))
    return np.concatenate([[0.0], np.cumsum(d)])


def resample(path: np.ndarray, ds: float) -> np.ndarray:
    """Resample a polyline at constant spacing ``ds`` (keeps the end point)."""
    path = np.asarray(path, dtype=float)
    if len(path) < 2:
        return path.copy()
    s = cumulative_s(path)
    keep = np.concatenate([[True], np.diff(s) > 1e-9])
    path, s = path[keep], s[keep]
    if len(path) < 2:
        return path.copy()
    n = max(int(math.ceil(s[-1] / ds)), 1)
    t = np.linspace(0.0, s[-1], n + 1)
    return np.column_stack([np.interp(t, s, path[:, 0]), np.interp(t, s, path[:, 1])])


def headings(path: np.ndarray) -> np.ndarray:
    if len(path) < 2:
        return np.zeros(len(path))
    d = np.diff(path, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    return np.concatenate([h, h[-1:]])


def poses_of(path: np.ndarray) -> np.ndarray:
    return np.column_stack([path, headings(path)])


def curvature(path: np.ndarray) -> np.ndarray:
    """Discrete curvature (1/m) at the interior points of a resampled polyline (zeros at the ends)."""
    if len(path) < 3:
        return np.zeros(len(path))
    a, b, c = path[:-2], path[1:-1], path[2:]
    ab = np.hypot(*(b - a).T)
    bc = np.hypot(*(c - b).T)
    ca = np.hypot(*(a - c).T)
    cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    denom = ab * bc * ca
    k = np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
    return np.concatenate([[0.0], k, [0.0]])


def project(path: np.ndarray, point: np.ndarray) -> tuple[float, float, int]:
    """Project ``point`` on the polyline: (arc length s, signed lateral offset (+ left), segment index)."""
    if len(path) < 2:
        return 0.0, float(np.hypot(*(np.asarray(point) - path[0]))) if len(path) else 0.0, 0
    a, b = path[:-1], path[1:]
    d = b - a
    l2 = np.maximum((d ** 2).sum(1), 1e-12)
    t = np.clip(((point - a) * d).sum(1) / l2, 0.0, 1.0)
    proj = a + d * t[:, None]
    dist = np.hypot(*(point - proj).T)
    i = int(np.argmin(dist))
    s = cumulative_s(path)[i] + t[i] * math.sqrt(l2[i])
    cross = d[i, 0] * (point[1] - a[i, 1]) - d[i, 1] * (point[0] - a[i, 0])
    return float(s), float(math.copysign(dist[i], cross) if cross != 0 else dist[i]), i


def project_many(path: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Vectorised :func:`project` -> N x 2 array of (s, lateral)."""
    points = np.atleast_2d(points)
    if len(points) == 0 or len(path) < 2:
        return np.zeros((len(points), 2))
    a, b = path[:-1], path[1:]
    d = b - a
    l2 = np.maximum((d ** 2).sum(1), 1e-12)
    rel = points[:, None, :] - a[None, :, :]
    t = np.clip((rel * d[None]).sum(-1) / l2[None], 0.0, 1.0)
    proj = a[None] + d[None] * t[..., None]
    dist = np.hypot(points[:, None, 0] - proj[..., 0], points[:, None, 1] - proj[..., 1])
    i = np.argmin(dist, axis=1)
    rows = np.arange(len(points))
    s0 = cumulative_s(path)
    s = s0[i] + t[rows, i] * np.sqrt(l2[i])
    cross = d[i, 0] * rel[rows, i, 1] - d[i, 1] * rel[rows, i, 0]
    lat = np.where(cross >= 0, 1.0, -1.0) * dist[rows, i]
    return np.column_stack([s, lat])


def point_at(path: np.ndarray, s: float) -> tuple[np.ndarray, float]:
    """Point and heading at arc length ``s`` (clamped)."""
    cs = cumulative_s(path)
    s = float(np.clip(s, 0.0, cs[-1] if len(cs) else 0.0))
    i = int(np.clip(np.searchsorted(cs, s) - 1, 0, max(len(path) - 2, 0)))
    seg = path[i + 1] - path[i]
    L = float(np.hypot(*seg)) or 1e-9
    t = (s - cs[i]) / L
    return path[i] + seg * t, math.atan2(seg[1], seg[0])


def offset_path(ref: np.ndarray, offsets: np.ndarray) -> np.ndarray:
    """Shift every point of the (resampled) reference laterally by ``offsets`` (+ left)."""
    h = headings(ref)
    n = np.column_stack([-np.sin(h), np.cos(h)])
    return ref + n * offsets[:, None]


def rect_point_distance(poses: np.ndarray, points: np.ndarray, fp: Footprint) -> np.ndarray:
    """Distance from each point to each footprint rectangle -> (n_poses, n_points); 0 inside."""
    if len(points) == 0 or len(poses) == 0:
        return np.full((len(poses), len(points)), np.inf)
    dx = points[None, :, 0] - poses[:, None, 0]
    dy = points[None, :, 1] - poses[:, None, 1]
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    ex = np.maximum(np.maximum(-fp.xr - lx, lx - fp.xf), 0.0)
    ey = np.maximum(np.abs(ly) - fp.hw, 0.0)
    return np.hypot(ex, ey)


def swept_min_distance(poses: np.ndarray, points: np.ndarray, fp: Footprint) -> float:
    if len(points) == 0 or len(poses) == 0:
        return math.inf
    return float(rect_point_distance(poses, points, fp).min())


def footprint_points(poses: np.ndarray, fp: Footprint, n_side: int = 4) -> np.ndarray:
    """Perimeter sample points of every pose in the map frame -> (n_poses * k, 2)."""
    o = fp.outline(n_side)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    x = poses[:, 0:1] + o[None, :, 0] * c - o[None, :, 1] * s
    y = poses[:, 1:2] + o[None, :, 0] * s + o[None, :, 1] * c
    return np.column_stack([x.ravel(), y.ravel()])


def disc_polygon(cx: float, cy: float, r: float, n: int = 16) -> np.ndarray:
    a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def point_in_polygon(points: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Even-odd rule, vectorised over points."""
    points = np.atleast_2d(points)
    x, y = points[:, 0][:, None], points[:, 1][:, None]
    px, py = poly[:, 0][None, :], poly[:, 1][None, :]
    qx, qy = np.roll(poly[:, 0], -1)[None, :], np.roll(poly[:, 1], -1)[None, :]
    cond = (py > y) != (qy > y)
    xin = (qx - px) * (y - py) / np.where(qy - py == 0, 1e-12, qy - py) + px
    return (np.sum(cond & (x < xin), axis=1) % 2) == 1
