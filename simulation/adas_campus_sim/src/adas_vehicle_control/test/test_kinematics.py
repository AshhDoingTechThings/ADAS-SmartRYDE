"""Unit tests for Ackermann kinematics and the simulated actuator model."""
import math

import pytest

from adas_vehicle_control.kinematics import (LongitudinalConfig, LongitudinalState, Pose2D, ackermann_wheel_angles,
                                             bicycle_angle_from_wheels, integrate_bicycle, longitudinal_step,
                                             min_turning_radius, rate_limit, rear_wheel_speeds, twist_to_ackermann)

L, TF, TR = 1.65, 0.90, 0.98
MAX = math.radians(30)


def test_twist_to_ackermann_basic():
    v, steer = twist_to_ackermann(0.5, 0.5 * math.tan(0.2) / L, L, MAX)
    assert v == 0.5 and steer == pytest.approx(0.2)


def test_twist_to_ackermann_clamps_and_cannot_rotate_in_place():
    _, steer = twist_to_ackermann(0.5, 10.0, L, MAX)
    assert steer == pytest.approx(MAX)
    v, steer = twist_to_ackermann(0.0, 1.0, L, MAX, last_steer=0.1)
    assert v == 0.0 and steer == 0.1, "pure rotation request must not change steering or move"


def test_twist_to_ackermann_reverse_curvature_sign():
    # reversing with positive yaw rate: omega = v*tan(d)/L  ->  d = atan(L*omega/v) < 0
    v, steer = twist_to_ackermann(-0.5, 0.1, L, MAX)          # 18 deg: inside the 30 deg limit
    assert v == -0.5 and steer == pytest.approx(math.atan(L * 0.1 / -0.5))


def test_ackermann_inner_wheel_turns_more():
    left, right = ackermann_wheel_angles(math.radians(20), L, TF)
    assert left > math.radians(20) > right > 0
    # both wheels share the same instantaneous centre of rotation
    r = L / math.tan(math.radians(20))
    assert L / math.tan(left) == pytest.approx(r - TF / 2)
    assert L / math.tan(right) == pytest.approx(r + TF / 2)


def test_bicycle_angle_roundtrip():
    for deg in (-30, -10, 0, 5, 25, 30):
        d = math.radians(deg)
        assert bicycle_angle_from_wheels(*ackermann_wheel_angles(d, L, TF)) == pytest.approx(d, abs=1e-9)


def test_rear_differential():
    vl, vr = rear_wheel_speeds(1.0, math.radians(20), L, TR)
    assert vl < 1.0 < vr and (vl + vr) / 2 == pytest.approx(1.0)


def test_min_turning_radius():
    assert min_turning_radius(L, MAX) == pytest.approx(2.858, abs=1e-3)


def test_rate_limit():
    assert rate_limit(0.0, 1.0, 0.5, 0.1) == pytest.approx(0.05)
    assert rate_limit(0.0, -1.0, 0.5, 0.1) == pytest.approx(-0.05)


def test_longitudinal_throttle_defaults_zero_and_stop_cuts_throttle():
    cfg = LongitudinalConfig()
    s = LongitudinalState()
    assert s.throttle == 0.0
    for _ in range(100):
        s = longitudinal_step(s, 0.5, False, 0.02, cfg)
    assert s.speed_cmd == pytest.approx(0.5) and s.throttle > 0.1 and s.brake < 0.05
    s = longitudinal_step(s, 0.5, True, 0.02, cfg)
    assert s.throttle == 0.0, "throttle must be cut immediately on stop"
    for _ in range(50):
        s = longitudinal_step(s, 0.5, True, 0.02, cfg)
    assert s.speed_cmd == 0.0 and s.brake > 0.9


def test_longitudinal_respects_limits():
    cfg = LongitudinalConfig(max_speed=0.5, max_acceleration=0.5)
    s = longitudinal_step(LongitudinalState(), 5.0, False, 0.1, cfg)
    assert s.speed_cmd == pytest.approx(0.05)          # accel limit
    for _ in range(100):
        s = longitudinal_step(s, 5.0, False, 0.1, cfg)
    assert s.speed_cmd == pytest.approx(0.5)            # speed cap
    s = longitudinal_step(s, -1.0, False, 0.1, cfg)
    assert s.speed_cmd >= 0.0                           # no reverse by default


def test_integrate_bicycle_circle():
    pose = Pose2D()
    steer = math.radians(20)
    r = L / math.tan(steer)
    for _ in range(1000):
        pose, _ = integrate_bicycle(pose, 1.0, steer, L, 0.01)   # 10 m along a circle of radius r
    ang = 10.0 / r
    assert pose.x == pytest.approx(r * math.sin(ang), abs=1e-6)
    assert pose.y == pytest.approx(r * (1 - math.cos(ang)), abs=1e-6)


def test_effective_max_speed_override_and_hard_cap():
    from adas_vehicle_control.config_utils import effective_max_speed
    v = {"max_speed": 0.5, "hard_max_speed": 3.0}
    assert effective_max_speed(v) == 0.5                 # default: vehicle_dimensions.yaml
    assert effective_max_speed(v, 0.0) == 0.5
    assert effective_max_speed(v, 1.5) == 1.5            # launch override
    assert effective_max_speed(v, 3.0) == 3.0
    for bad in (3.01, -1.0, float("nan")):
        with pytest.raises(ValueError):
            effective_max_speed(v, bad)
