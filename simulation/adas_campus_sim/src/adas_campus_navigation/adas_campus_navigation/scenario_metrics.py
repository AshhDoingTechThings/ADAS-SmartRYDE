"""Pure metric helpers for scenario evaluation (no ROS dependency)."""
from __future__ import annotations

import math
from typing import Sequence

Point = tuple[float, float]


def footprint_polygon(x: float, y: float, yaw: float, rear: float = 0.35, front: float = 2.05,
                      half_width: float = 0.60) -> list[Point]:
    """Vehicle body rectangle in the world for a base_footprint pose (rear-axle origin)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(front, half_width), (-rear, half_width), (-rear, -half_width), (front, -half_width)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def rect_polygon(cx: float, cy: float, length: float, width: float, yaw: float) -> list[Point]:
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2.0, width / 2.0
    return [(cx + c * px - s * py, cy + s * px + c * py) for px, py in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


def _point_segment_distance(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def _edges(poly: Sequence[Point]):
    n = len(poly)
    for i in range(n):
        yield poly[i], poly[(i + 1) % n]


def _convex_overlap(p: Sequence[Point], q: Sequence[Point]) -> bool:
    """Separating-axis test for two convex polygons."""
    for poly in (p, q):
        for a, b in _edges(poly):
            nx, ny = b[1] - a[1], a[0] - b[0]
            pp = [nx * x + ny * y for x, y in p]
            qq = [nx * x + ny * y for x, y in q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def polygon_distance(p: Sequence[Point], q: Sequence[Point]) -> float:
    """Minimum distance between two convex polygons (0 if they overlap)."""
    if _convex_overlap(p, q):
        return 0.0
    best = math.inf
    for v in p:
        for a, b in _edges(q):
            best = min(best, _point_segment_distance(v, a, b))
    for v in q:
        for a, b in _edges(p):
            best = min(best, _point_segment_distance(v, a, b))
    return best


def polygon_circle_distance(p: Sequence[Point], c: Point, r: float) -> float:
    """Distance from a convex polygon to a circle (0 if overlapping)."""
    inside = all(((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) >= 0 for a, b in _edges(p)) or \
        all(((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) <= 0 for a, b in _edges(p))
    if inside:
        return 0.0
    d = min(_point_segment_distance(c, a, b) for a, b in _edges(p))
    return max(0.0, d - r)


def resample_by_distance(points: Sequence[Point], spacing: float) -> list[Point]:
    """Keep points at least ``spacing`` apart along the sequence."""
    if not points:
        return []
    out = [points[0]]
    for p in points[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= spacing:
            out.append(p)
    return out


def three_point_curvature(a: Point, b: Point, c: Point) -> float:
    """Unsigned curvature of the circle through three points."""
    ab = math.hypot(b[0] - a[0], b[1] - a[1])
    bc = math.hypot(c[0] - b[0], c[1] - b[1])
    ca = math.hypot(a[0] - c[0], a[1] - c[1])
    if ab * bc * ca == 0.0:
        return 0.0
    area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
    return 2.0 * area2 / (ab * bc * ca)


def max_path_curvature(points: Sequence[Point], spacing: float = 0.5) -> float:
    pts = resample_by_distance(points, spacing)
    if len(pts) < 3:
        return 0.0
    return max(three_point_curvature(pts[i - 1], pts[i], pts[i + 1]) for i in range(1, len(pts) - 1))


def min_executed_turning_radius(poses: Sequence[tuple[float, float, float]], window: float = 1.0) -> float:
    """Smallest turning radius actually driven: |delta yaw| / distance over ``window`` metres.

    A rotation in place gives a radius of ~0, which would fail any Ackermann check.
    """
    if len(poses) < 2:
        return math.inf
    best = math.inf
    j = 0
    cum = [0.0]
    for i in range(1, len(poses)):
        cum.append(cum[-1] + math.hypot(poses[i][0] - poses[i - 1][0], poses[i][1] - poses[i - 1][1]))
    for i in range(len(poses)):
        while j < len(poses) and cum[j] - cum[i] < window:
            j += 1
        if j >= len(poses):
            break
        dyaw = abs(math.atan2(math.sin(poses[j][2] - poses[i][2]), math.cos(poses[j][2] - poses[i][2])))
        if dyaw > 1e-3:
            best = min(best, (cum[j] - cum[i]) / dyaw)
    return best
