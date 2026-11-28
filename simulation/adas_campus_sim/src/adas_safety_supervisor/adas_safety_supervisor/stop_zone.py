"""Stop-zone geometry: is any range return inside the corridor the cart is
about to sweep?  Pure numpy, no ROS dependency.

The corridor follows the arc implied by the current steering angle (bicycle
model about the rear axle, ``base_link``), starts at the front bumper and has
length ``base_length + time_headway * |speed|`` (clamped). Using the arc
instead of a straight box avoids stopping for objects the cart is steering
around, and lets a stopped cart point its wheels at free space and resume.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class StopZoneConfig:
    front_x: float = 2.05            # base_link -> front bumper [m]
    half_width: float = 0.60         # half body width [m]
    lateral_margin: float = 0.20     # extra each side [m]
    base_length: float = 1.2         # zone length at standstill [m]
    time_headway: float = 2.0        # extra length per m/s [s]
    max_length: float = 4.0          # [m]
    wheelbase: float = 1.65          # [m]
    min_points: int = 2              # returns needed to declare an obstacle (noise rejection)
    # Near-field guard: any return this close to the FRONT half of the body stops the cart,
    # regardless of steering (catches lateral intrusions the arc corridor would miss).
    near_field_margin: float = 0.45  # [m]
    near_field_x_min: float = 0.8    # [m] only the front part of the body (ahead of the seats)
    # Caution corridor: wider/longer arc corridor -> speed cap (no state change).
    caution_lateral_margin: float = 1.2   # [m] beyond the half width
    caution_length: float = 4.0           # [m] ahead of the bumper
    caution_speed: float = 0.25           # [m/s]


def zone_length(cfg: StopZoneConfig, speed: float) -> float:
    return min(cfg.base_length + cfg.time_headway * abs(speed), cfg.max_length)


def points_in_zone(points_xy: np.ndarray, steering: float, speed: float, cfg: StopZoneConfig) -> np.ndarray:
    """Boolean mask of ``points_xy`` (N x 2, base_link frame) inside the stop zone."""
    return points_in_corridor(points_xy, steering, cfg.half_width + cfg.lateral_margin, zone_length(cfg, speed), cfg)


def points_in_near_field(points_xy: np.ndarray, cfg: StopZoneConfig) -> np.ndarray:
    """Returns within ``near_field_margin`` of the front part of the body (any steering)."""
    if points_xy.size == 0:
        return np.zeros(0, dtype=bool)
    x, y = points_xy[:, 0], points_xy[:, 1]
    m = cfg.near_field_margin
    return (x >= cfg.near_field_x_min) & (x <= cfg.front_x + m) & (np.abs(y) <= cfg.half_width + m)


def caution_in_corridor(points_xy: np.ndarray, steering: float, cfg: StopZoneConfig) -> tuple[bool, float]:
    """Is anything in the wide caution corridor? Returns (present, nearest distance from the bumper)."""
    mask = points_in_corridor(points_xy, steering, cfg.half_width + cfg.caution_lateral_margin,
                              cfg.caution_length, cfg)
    if int(mask.sum()) < cfg.min_points:
        return False, math.inf
    pts = points_xy[mask]
    return True, float(np.min(np.hypot(pts[:, 0] - cfg.front_x, pts[:, 1])))


def points_in_corridor(points_xy: np.ndarray, steering: float, hw: float, length: float,
                       cfg: StopZoneConfig) -> np.ndarray:
    """Points inside the arc corridor of half-width ``hw`` and ``length`` ahead of the bumper."""
    if points_xy.size == 0:
        return np.zeros(0, dtype=bool)
    x, y = points_xy[:, 0], points_xy[:, 1]
    kappa = math.tan(steering) / cfg.wheelbase
    if abs(kappa) < 1e-3:
        return (x >= cfg.front_x) & (x <= cfg.front_x + length) & (np.abs(y) <= hw)
    r_path = 1.0 / abs(kappa)
    sign = 1.0 if kappa > 0 else -1.0
    cy = sign * r_path                        # turning centre (0, cy)
    r = np.hypot(x, y - cy)
    r_outer = math.hypot(r_path + hw, cfg.front_x)
    radial_ok = (r >= max(r_path - hw, 0.0)) & (r <= r_outer)
    # angle travelled around the centre from the base_link origin, + = forward
    if sign > 0:
        phi = np.arctan2(y - cy, x) + math.pi / 2.0
    else:
        phi = math.pi / 2.0 - np.arctan2(y - cy, x)
    phi = (phi + math.pi) % (2.0 * math.pi) - math.pi
    phi_front = math.atan2(cfg.front_x, r_path)
    r_front = math.hypot(r_path, cfg.front_x)
    angular_ok = (phi >= phi_front) & (phi <= phi_front + length / r_front)
    return radial_ok & angular_ok


def obstacle_in_zone(points_xy: np.ndarray, steering: float, speed: float, cfg: StopZoneConfig) -> tuple[bool, float]:
    """Return (obstacle_present, distance_from_front_bumper_to_nearest_point).

    Combines the arc stop corridor and the steering-independent near-field guard.
    """
    mask = points_in_zone(points_xy, steering, speed, cfg) | points_in_near_field(points_xy, cfg)
    n = int(mask.sum())
    if n < cfg.min_points:
        return False, math.inf
    pts = points_xy[mask]
    d = float(np.min(np.hypot(pts[:, 0] - cfg.front_x, pts[:, 1])))
    return True, d


def scan_to_points(ranges: np.ndarray, angle_min: float, angle_increment: float, range_min: float,
                   range_max: float, mount_x: float, mount_y: float, mount_yaw: float) -> np.ndarray:
    """Convert a planar LaserScan to N x 2 points in base_link."""
    ranges = np.asarray(ranges, dtype=float)
    ang = angle_min + angle_increment * np.arange(ranges.size)
    ok = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    r, a = ranges[ok], ang[ok] + mount_yaw
    return np.column_stack((mount_x + r * np.cos(a), mount_y + r * np.sin(a)))


def zone_outline(steering: float, speed: float, cfg: StopZoneConfig, n: int = 12) -> list[tuple[float, float]]:
    """Closed polyline of the zone (base_link) for visualisation."""
    hw = cfg.half_width + cfg.lateral_margin
    length = zone_length(cfg, speed)
    kappa = math.tan(steering) / cfg.wheelbase
    left: list[tuple[float, float]] = []
    right: list[tuple[float, float]] = []
    for i in range(n + 1):
        s = length * i / n
        if abs(kappa) < 1e-3:
            cx, cyy, th = cfg.front_x + s, 0.0, 0.0
        else:
            r_path = 1.0 / kappa
            phi0 = math.atan2(cfg.front_x, abs(r_path))
            phi = phi0 + s / math.hypot(abs(r_path), cfg.front_x)
            # point on the arc traced by the front-bumper centre
            rf = math.hypot(abs(r_path), cfg.front_x)
            cx = rf * math.sin(phi)
            cyy = r_path - math.copysign(rf * math.cos(phi), r_path)
            th = math.copysign(phi, r_path)
        left.append((cx - hw * math.sin(th), cyy + hw * math.cos(th)))
        right.append((cx + hw * math.sin(th), cyy - hw * math.cos(th)))
    return left + right[::-1] + [left[0]]
