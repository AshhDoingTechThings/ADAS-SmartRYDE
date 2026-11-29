"""Behaviour restriction handling: it can only lower speed, a stale restriction holds, supervisor stays final."""
import pytest

from adas_safety_supervisor.state_machine import DriveRequest, Inputs, SafetySupervisor, State, SupervisorConfig

CRIT = ("scan", "odometry", "camera")


def inp(now, **kw):
    base = dict(now=now, sensor_stamps={k: now - 0.01 for k in CRIT}, localization_std=0.1,
                autonomous_request=DriveRequest(0.5, 0.1, now - 0.01), behavior_required=True,
                behavior_limit=0.5, behavior_stamp=now - 0.05)
    base.update(kw)
    return Inputs(**base)


def armed():
    s = SafetySupervisor(SupervisorConfig(behavior_timeout=0.5))
    s.step(inp(0.0))
    assert s.command("ARM_AUTONOMOUS", 0.0)[0]
    return s


def test_limit_lowers_speed():
    s = armed()
    out = s.step(inp(0.1, behavior_limit=0.3))
    assert out.speed == pytest.approx(0.3) and any("BEHAVIOR_LIMIT" in r for r in out.reasons)


def test_limit_can_never_raise_speed():
    s = armed()
    out = s.step(inp(0.1, behavior_limit=5.0, autonomous_request=DriveRequest(9.0, 0.0, 0.09)))
    assert out.speed == pytest.approx(0.5)             # still the supervisor cap


def test_zero_limit_holds_stopped_without_state_change():
    s = armed()
    out = s.step(inp(0.1, behavior_limit=0.0, behavior_reason="WAIT_FOR_CLEAR_PATH:GROUP"))
    assert out.speed == 0.0 and out.stop_active and out.state == State.AUTONOMOUS_SIM
    assert out.hold_reason.startswith("BEHAVIOR_HOLD")


def test_stale_or_missing_restriction_holds_when_required():
    s = armed()
    out = s.step(inp(2.0, behavior_stamp=1.0))
    assert out.speed == 0.0 and out.hold_reason == "BEHAVIOR_RESTRICTION_STALE"
    out = s.step(inp(2.1, behavior_stamp=None, behavior_limit=None))
    assert out.speed == 0.0 and out.hold_reason == "BEHAVIOR_RESTRICTION_STALE"


def test_not_required_keeps_existing_behaviour():
    s = armed()
    out = s.step(inp(0.1, behavior_required=False, behavior_limit=None, behavior_stamp=None))
    assert out.speed == pytest.approx(0.5)


def test_permissive_restriction_cannot_override_protective_stop():
    s = armed()
    out = s.step(inp(0.1, obstacle_in_stop_zone=True, obstacle_reason="OBSTACLE_IN_STOP_ZONE", behavior_limit=0.5))
    assert out.state == State.PROTECTIVE_STOP and out.speed == 0.0


def test_permissive_restriction_cannot_clear_estop():
    s = armed()
    s.command("ESTOP", 0.2)
    out = s.step(inp(0.3, behavior_limit=0.5))
    assert out.state == State.EMERGENCY_STOP and out.speed == 0.0


def test_manual_mode_not_affected():
    s = SafetySupervisor(SupervisorConfig())
    s.step(inp(0.0))
    assert s.command("ARM_MANUAL", 0.0)[0]
    out = s.step(inp(0.1, manual_request=DriveRequest(0.4, 0.0, 0.09), behavior_limit=0.0))
    assert out.speed == pytest.approx(0.4)
