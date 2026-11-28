"""Unit tests for the simulation safety supervisor (pure logic, no ROS)."""
import math

import numpy as np
import pytest

from adas_safety_supervisor.state_machine import (DriveRequest, Inputs, SafetySupervisor, State,
                                                  SupervisorConfig)
from adas_safety_supervisor.stop_zone import (StopZoneConfig, obstacle_in_zone, points_in_zone, scan_to_points,
                                              zone_outline)

CRIT = ("scan", "odometry", "camera")


def healthy(now: float, **kw) -> Inputs:
    base = dict(now=now, sensor_stamps={k: now - 0.01 for k in CRIT}, localization_std=0.1,
                autonomous_request=DriveRequest(0.5, 0.1, now - 0.01))
    base.update(kw)
    return Inputs(**base)


def armed(t: float = 0.0) -> SafetySupervisor:
    s = SafetySupervisor(SupervisorConfig())
    s.step(healthy(t))
    ok, msg = s.command("ARM_AUTONOMOUS", t)
    assert ok, msg
    return s


def test_starts_disarmed_and_never_moves():
    s = SafetySupervisor()
    out = s.step(healthy(0.0))
    assert out.state == State.DISARMED and out.speed == 0.0 and out.stop_active


def test_arming_requires_healthy_sensors():
    s = SafetySupervisor()
    s.step(healthy(0.0, sensor_stamps={"scan": None, "odometry": 0.0, "camera": 0.0}))
    ok, msg = s.command("ARM_AUTONOMOUS", 0.0)
    assert not ok and "scan" in msg
    assert s.state == State.DISARMED


def test_arming_autonomous_requires_localization():
    s = SafetySupervisor()
    s.step(healthy(0.0, localization_std=5.0))
    ok, msg = s.command("ARM_AUTONOMOUS", 0.0)
    assert not ok and "LOCALIZATION" in msg
    ok, _ = s.command("ARM_MANUAL", 0.0)          # manual mode does not need localisation
    assert ok and s.state == State.MANUAL_SIM


def test_passes_limited_command_when_armed():
    s = armed()
    out = s.step(healthy(0.1, autonomous_request=DriveRequest(9.0, 2.0, 0.09)))
    assert out.state == State.AUTONOMOUS_SIM
    assert out.speed == pytest.approx(0.5)                      # speed capped
    assert out.steering == pytest.approx(math.radians(30.0))    # steering capped
    assert not out.stop_active


def test_reverse_blocked_by_default():
    s = armed()
    out = s.step(healthy(0.1, autonomous_request=DriveRequest(-0.4, 0.0, 0.09)))
    assert out.speed == 0.0


def test_estop_latches_until_reset_then_requires_rearm():
    s = armed()
    s.command("ESTOP", 1.0)
    for t in np.arange(1.0, 5.0, 0.05):
        out = s.step(healthy(float(t)))
        assert out.state == State.EMERGENCY_STOP and out.speed == 0.0 and out.stop_active
    ok, _ = s.command("ARM_AUTONOMOUS", 5.0)
    assert not ok, "must not arm out of a latched E-stop"
    ok, _ = s.command("DISARM", 5.0)
    assert not ok, "DISARM must not clear a latched E-stop"
    ok, _ = s.command("RESET", 5.0)
    assert ok and s.state == State.DISARMED
    assert s.step(healthy(5.1)).speed == 0.0, "still stopped after reset until re-armed"


@pytest.mark.parametrize("sensor", CRIT)
def test_stale_sensor_latches_fault(sensor):
    s = armed()
    stamps = {k: 0.0 for k in CRIT}
    out = s.step(healthy(2.0, sensor_stamps={**{k: 1.99 for k in CRIT}, sensor: 0.0}))
    assert out.state == State.SENSOR_FAULT and out.speed == 0.0 and out.stop_active
    # sensor comes back: still latched
    out = s.step(healthy(3.0))
    assert out.state == State.SENSOR_FAULT and out.speed == 0.0
    del stamps


def test_sensor_fault_reset_refused_while_stale_then_accepted():
    s = armed()
    s.step(healthy(2.0, sensor_stamps={"scan": 0.0, "odometry": 1.99, "camera": 1.99}))
    ok, msg = s.command("RESET", 2.0)
    assert not ok and "stale" in msg
    s.step(healthy(3.0))
    ok, _ = s.command("RESET", 3.0)
    assert ok and s.state == State.DISARMED


def test_obstacle_protective_stop_and_auto_resume():
    s = armed()
    out = s.step(healthy(1.0, obstacle_in_stop_zone=True, obstacle_reason="OBSTACLE"))
    assert out.state == State.PROTECTIVE_STOP and out.speed == 0.0 and out.stop_active
    out = s.step(healthy(1.5))                     # clear, but not long enough
    assert out.state == State.PROTECTIVE_STOP
    out = s.step(healthy(3.6))                     # > protective_clear_time (2 s) after clearing
    assert out.state == State.AUTONOMOUS_SIM and out.speed > 0


def test_protective_stop_lets_wheels_steer_but_not_move():
    s = armed()
    out = s.step(healthy(1.0, obstacle_in_stop_zone=True, autonomous_request=DriveRequest(0.5, 0.3, 0.99)))
    assert out.speed == 0.0 and out.steering == pytest.approx(0.3)


def test_localization_loss_stops_autonomous_but_not_manual():
    s = armed()
    out = s.step(healthy(1.0, localization_std=2.0))
    assert out.state == State.PROTECTIVE_STOP and "LOCALIZATION" in out.reasons[0]
    out = s.step(healthy(5.0, localization_std=2.0))
    assert out.state == State.PROTECTIVE_STOP and out.speed == 0.0
    m = SafetySupervisor()
    m.step(healthy(0.0))
    m.command("ARM_MANUAL", 0.0)
    out = m.step(healthy(1.0, localization_std=2.0, manual_request=DriveRequest(0.3, 0.0, 0.99)))
    assert out.state == State.MANUAL_SIM and out.speed == pytest.approx(0.3)


def test_command_timeout_holds_stopped():
    s = armed()
    out = s.step(healthy(5.0, autonomous_request=DriveRequest(0.5, 0.0, 4.0)))  # 1 s old > 0.5 s
    assert out.speed == 0.0 and out.stop_active and out.hold_reason == "NO_FRESH_COMMAND"
    assert out.state == State.AUTONOMOUS_SIM


def test_events_are_recorded():
    s = armed()
    s.command("ESTOP", 1.0)
    assert [e.to_state for e in s.events] == [State.AUTONOMOUS_SIM, State.EMERGENCY_STOP]


# ------------------------------------------------------------- stop zone ----
CFG = StopZoneConfig()


def test_zone_straight_ahead():
    pts = np.array([[CFG.front_x + 0.8, 0.0], [CFG.front_x + 0.9, 0.1]])
    hit, d = obstacle_in_zone(pts, 0.0, 0.0, CFG)
    assert hit and d == pytest.approx(0.8, abs=1e-6)


def test_zone_ignores_points_beside_and_behind():
    pts = np.array([[CFG.front_x + 0.8, 2.0], [CFG.front_x + 0.8, -2.0], [0.5, 0.0], [-1.0, 0.0]])
    assert not points_in_zone(pts, 0.0, 0.0, CFG).any()


def test_zone_grows_with_speed():
    pts = np.array([[CFG.front_x + 1.8, 0.0], [CFG.front_x + 1.9, 0.0]])
    assert not obstacle_in_zone(pts, 0.0, 0.0, CFG)[0]       # 1.2 m zone at standstill
    assert obstacle_in_zone(pts, 0.0, 0.5, CFG)[0]           # 2.2 m zone at 0.5 m/s


def test_zone_follows_steering_arc():
    # obstacle straight ahead 2.5 m beyond the bumper, slightly right
    pts = np.array([[CFG.front_x + 1.5, -0.5], [CFG.front_x + 1.5, -0.6]])
    assert obstacle_in_zone(pts, 0.0, 0.5, CFG)[0]                       # straight: hit
    assert not obstacle_in_zone(pts, math.radians(25), 0.5, CFG)[0]      # turning left: clear


def test_scan_to_points_mount_offset():
    pts = scan_to_points(np.array([1.0, np.inf, 0.05]), 0.0, 0.1, 0.15, 12.0, 2.1, 0.0, 0.0)
    assert pts.shape == (1, 2) and pts[0, 0] == pytest.approx(3.1)


def test_zone_outline_closed():
    for steer in (0.0, 0.3, -0.3):
        o = zone_outline(steer, 0.5, CFG)
        assert o[0] == o[-1] and len(o) > 10


def test_near_field_guard_catches_lateral_intrusion_while_turning():
    from adas_safety_supervisor.stop_zone import points_in_near_field
    # pedestrian 0.3 m beside the front-right corner, cart steering left (outside the arc corridor)
    pts = np.array([[1.6, -0.9], [1.65, -0.92]])
    assert not points_in_zone(pts, math.radians(25), 0.5, CFG).any()
    assert points_in_near_field(pts, CFG).all()
    assert obstacle_in_zone(pts, math.radians(25), 0.5, CFG)[0]


def test_near_field_ignores_rear_half_and_far_points():
    from adas_safety_supervisor.stop_zone import points_in_near_field
    pts = np.array([[0.2, 0.9], [-0.3, -0.8], [1.5, 1.6]])
    assert not points_in_near_field(pts, CFG).any()


def test_caution_corridor_and_speed_limit():
    from adas_safety_supervisor.stop_zone import caution_in_corridor
    pts = np.array([[CFG.front_x + 3.0, 1.5], [CFG.front_x + 3.1, 1.5]])     # beside the lane, 3 m ahead
    assert not obstacle_in_zone(pts, 0.0, 0.5, CFG)[0]
    present, d = caution_in_corridor(pts, 0.0, CFG)
    assert present and d == pytest.approx(math.hypot(3.0, 1.5), abs=1e-6)
    s = armed()
    out = s.step(healthy(0.1, speed_limit=0.25, speed_limit_reason="CAUTION"))
    assert out.state == State.AUTONOMOUS_SIM and out.speed == pytest.approx(0.25) and "CAUTION" in out.reasons
