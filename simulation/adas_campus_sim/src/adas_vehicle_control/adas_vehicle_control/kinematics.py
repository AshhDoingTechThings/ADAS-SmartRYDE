"""Ackermann / bicycle-model kinematics and actuator models (no ROS dependency).

Conventions: base_link = rear-axle centre, +x forward, +y left, positive
steering angle = left turn. Angles in radians, speeds in m/s.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


def twist_to_ackermann(v: float, omega: float, wheelbase: float, max_steer: float,
                       last_steer: float = 0.0, min_speed_for_steer: float = 0.02) -> tuple[float, float]:
    """Convert a (v, yaw-rate) command to (speed, bicycle steering angle).

    A car cannot yaw in place: if |v| is tiny the previous steering angle is
    held instead of computing atan(L*omega/0).
    """
    if abs(v) < min_speed_for_steer:
        return 0.0 if abs(v) < 1e-6 else v, last_steer
    steer = math.atan(wheelbase * omega / v)  # omega = v*tan(steer)/L holds for either sign of v
    return v, max(-max_steer, min(max_steer, steer))


def ackermann_wheel_angles(steer: float, wheelbase: float, track: float) -> tuple[float, float]:
    """Left/right front-wheel angles for a bicycle steering angle (ideal Ackermann)."""
    if abs(steer) < 1e-6:
        return 0.0, 0.0
    r = wheelbase / math.tan(steer)            # signed turning radius of rear-axle centre
    left = math.atan(wheelbase / (r - track / 2.0))
    right = math.atan(wheelbase / (r + track / 2.0))
    return left, right


def bicycle_angle_from_wheels(left: float, right: float) -> float:
    """Equivalent bicycle angle from measured left/right wheel angles.

    Uses cot(d) = (cot(dl) + cot(dr)) / 2, exact for ideal Ackermann linkage.
    """
    if abs(left) < 1e-6 and abs(right) < 1e-6:
        return 0.0
    if abs(left) < 1e-6 or abs(right) < 1e-6 or (left > 0) != (right > 0):
        return (left + right) / 2.0
    cot = (1.0 / math.tan(left) + 1.0 / math.tan(right)) / 2.0
    return math.atan(1.0 / cot)


def rear_wheel_speeds(v: float, steer: float, wheelbase: float, track: float) -> tuple[float, float]:
    """Linear speeds of left/right rear wheels (electronic differential)."""
    if abs(steer) < 1e-6:
        return v, v
    r = wheelbase / math.tan(steer)
    return v * (r - track / 2.0) / r, v * (r + track / 2.0) / r


def min_turning_radius(wheelbase: float, max_steer: float) -> float:
    return wheelbase / math.tan(max_steer)


def rate_limit(current: float, target: float, max_rate: float, dt: float) -> float:
    step = max_rate * dt
    return current + max(-step, min(step, target - current))


@dataclass
class LongitudinalState:
    speed_cmd: float = 0.0        # rate-limited speed actually sent to the traction joints
    throttle: float = 0.0         # 0..1 simulated pedal position
    brake: float = 0.0            # 0..1 simulated brake actuator position


@dataclass
class LongitudinalConfig:
    max_speed: float = 0.5
    hard_max_speed: float = 3.0
    allow_reverse: bool = False
    max_acceleration: float = 0.5
    max_deceleration: float = 1.0
    brake_deceleration: float = 2.5
    actuator_time_constant: float = 0.15


def longitudinal_step(state: LongitudinalState, target_speed: float, stop_active: bool, dt: float,
                      cfg: LongitudinalConfig) -> LongitudinalState:
    """Advance the simulated throttle/brake model by ``dt``.

    * throttle defaults to zero; it is only non-zero while accelerating or
      holding speed against (simulated) drag;
    * ``stop_active`` forces target 0, throttle 0 and the brake actuator to 1;
    * actuator positions follow their demand through a first-order lag.
    """
    cap = min(cfg.max_speed, cfg.hard_max_speed)
    lo = -cap if cfg.allow_reverse else 0.0
    target = 0.0 if stop_active else max(lo, min(cap, target_speed))

    accelerating = abs(target) > abs(state.speed_cmd) + 1e-4 and not stop_active
    if stop_active:
        rate = cfg.brake_deceleration
    elif accelerating:
        rate = cfg.max_acceleration
    else:
        rate = cfg.max_deceleration
    new_speed = rate_limit(state.speed_cmd, target, rate, dt)

    if stop_active:
        throttle_demand, brake_demand = 0.0, 1.0
    elif accelerating:
        throttle_demand, brake_demand = min(1.0, 0.25 + 0.75 * abs(target) / max(cap, 1e-3)), 0.0
    elif abs(target) < abs(state.speed_cmd) - 1e-4:
        throttle_demand = 0.0
        brake_demand = min(1.0, cfg.max_deceleration / cfg.brake_deceleration) if abs(target) < 1e-3 else 0.2
    elif abs(target) > 1e-3:
        throttle_demand, brake_demand = 0.15 + 0.5 * abs(target) / max(cap, 1e-3), 0.0  # cruise
    else:
        throttle_demand, brake_demand = 0.0, 0.3  # parked: hold brake lightly
    alpha = 1.0 - math.exp(-dt / max(cfg.actuator_time_constant, 1e-3))
    throttle = state.throttle + alpha * (throttle_demand - state.throttle)
    brake = state.brake + alpha * (brake_demand - state.brake)
    if stop_active:
        throttle = 0.0  # power-loss-safe default: throttle is cut immediately, not lagged
    return LongitudinalState(speed_cmd=new_speed, throttle=throttle, brake=brake)


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def integrate_bicycle(pose: Pose2D, v: float, steer: float, wheelbase: float, dt: float) -> tuple[Pose2D, float]:
    """Exact arc integration of the rear-axle bicycle model; returns (pose, yaw_rate)."""
    w = v * math.tan(steer) / wheelbase
    if abs(w) < 1e-9:
        nx = pose.x + v * dt * math.cos(pose.yaw)
        ny = pose.y + v * dt * math.sin(pose.yaw)
        return Pose2D(nx, ny, pose.yaw), 0.0
    nyaw = pose.yaw + w * dt
    nx = pose.x + v / w * (math.sin(nyaw) - math.sin(pose.yaw))
    ny = pose.y - v / w * (math.cos(nyaw) - math.cos(pose.yaw))
    return Pose2D(nx, ny, math.atan2(math.sin(nyaw), math.cos(nyaw))), w
