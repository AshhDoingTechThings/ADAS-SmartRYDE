"""Simulation-only safety supervisor state machine (no ROS dependency).

THIS IS NOT A CERTIFIED SAFETY SYSTEM. It exists to exercise the software
architecture in simulation. A real vehicle needs independent, hardware-level
safety engineering (hard-wired E-stop, independent brake, power-loss-safe
throttle return, functional-safety analysis) - see
docs/LIMITATIONS_AND_SAFETY.md.

States
------
DISARMED         default; zero speed, brake applied. Must be armed explicitly.
MANUAL_SIM       teleoperated in simulation (manual command topic).
AUTONOMOUS_SIM   Nav2 commands pass through (speed/steering limited).
PROTECTIVE_STOP  temporary stop (obstacle in stop zone / localisation degraded).
                 Clears automatically after the condition has been absent for
                 ``protective_clear_time`` seconds and returns to the mode it
                 interrupted.
EMERGENCY_STOP   latched. Only an explicit RESET leaves it (-> DISARMED).
SENSOR_FAULT     latched. A critical sensor/odometry stream went stale while
                 active. RESET is accepted only once every critical stream is
                 healthy again (-> DISARMED, must re-arm).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional


class State(str, Enum):
    DISARMED = "DISARMED"
    MANUAL_SIM = "MANUAL_SIM"
    AUTONOMOUS_SIM = "AUTONOMOUS_SIM"
    PROTECTIVE_STOP = "PROTECTIVE_STOP"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    SENSOR_FAULT = "SENSOR_FAULT"


ACTIVE_STATES = (State.MANUAL_SIM, State.AUTONOMOUS_SIM, State.PROTECTIVE_STOP)


@dataclass
class SupervisorConfig:
    """Tunable limits. Defaults are conservative simulation values."""

    max_speed: float = 0.5                     # m/s, walking pace default
    allow_reverse: bool = False
    max_steering_angle: float = math.radians(30.0)
    sensor_timeouts: dict[str, float] = field(default_factory=lambda: {
        "scan": 0.6, "odometry": 0.3, "camera": 0.6})
    command_timeout: float = 0.5               # s without a fresh drive request -> hold stopped
    protective_clear_time: float = 2.0         # s the protective condition must be absent
    localization_max_std: float = 0.8          # m, 1-sigma position std from AMCL covariance
    localization_timeout: float = 0.0          # s; 0 disables staleness check (AMCL publishes on motion)
    behavior_timeout: float = 0.5              # s; behaviour restriction older than this -> hold (when required)


@dataclass
class DriveRequest:
    speed: float
    steering: float
    stamp: float


@dataclass
class Inputs:
    """Snapshot of everything the supervisor looks at on one tick."""

    now: float
    sensor_stamps: dict[str, Optional[float]]
    obstacle_in_stop_zone: bool = False
    obstacle_reason: str = ""
    localization_std: Optional[float] = None
    localization_stamp: Optional[float] = None
    autonomous_request: Optional[DriveRequest] = None
    manual_request: Optional[DriveRequest] = None
    speed_limit: Optional[float] = None        # extra cap (e.g. caution corridor occupied)
    speed_limit_reason: str = ""
    # Behaviour-layer restriction (adas_behavior_planner). It can only LOWER the speed; it never raises
    # the cap, never steers and never clears a supervisor state. When required, a missing or stale
    # restriction holds the vehicle stopped in autonomous mode (fail-safe).
    behavior_required: bool = False
    behavior_limit: Optional[float] = None
    behavior_reason: str = ""
    behavior_stamp: Optional[float] = None


@dataclass
class Output:
    state: State
    speed: float
    steering: float
    stop_active: bool
    reasons: list[str]
    hold_reason: str = ""


@dataclass
class Event:
    stamp: float
    from_state: State
    to_state: State
    reason: str


class SafetySupervisor:
    """Deterministic, tick-driven supervisor. Feed ``step()`` at a fixed rate."""

    def __init__(self, config: SupervisorConfig | None = None) -> None:
        self.cfg = config or SupervisorConfig()
        self.state: State = State.DISARMED
        self._resume_state: State = State.DISARMED
        self._protective_clear_since: Optional[float] = None
        self._latched_reason: str = ""
        self._last_steering: float = 0.0
        self._last_now: float = 0.0
        self._last_inputs: Optional[Inputs] = None
        self.events: list[Event] = []

    # ------------------------------------------------------------------ helpers
    def _transition(self, new: State, now: float, reason: str) -> None:
        if new != self.state:
            self.events.append(Event(now, self.state, new, reason))
            self.state = new

    def stale_sensors(self, inputs: Inputs) -> list[str]:
        """Names of critical streams that are missing or older than their timeout."""
        stale = []
        for name, timeout in self.cfg.sensor_timeouts.items():
            stamp = inputs.sensor_stamps.get(name)
            if stamp is None or inputs.now - stamp > timeout:
                stale.append(name)
        return stale

    def localization_ok(self, inputs: Inputs) -> tuple[bool, str]:
        if inputs.localization_std is None:
            return False, "LOCALIZATION_UNAVAILABLE"
        if inputs.localization_std > self.cfg.localization_max_std:
            return False, f"LOCALIZATION_DEGRADED(std={inputs.localization_std:.2f}m)"
        if (self.cfg.localization_timeout > 0.0 and inputs.localization_stamp is not None
                and inputs.now - inputs.localization_stamp > self.cfg.localization_timeout):
            return False, "LOCALIZATION_STALE"
        return True, ""

    def _fresh(self, req: Optional[DriveRequest], now: float) -> Optional[DriveRequest]:
        if req is None or now - req.stamp > self.cfg.command_timeout:
            return None
        return req

    def _clamp(self, req: DriveRequest) -> tuple[float, float]:
        lo = -self.cfg.max_speed if self.cfg.allow_reverse else 0.0
        speed = min(max(req.speed, lo), self.cfg.max_speed)
        steer = min(max(req.steering, -self.cfg.max_steering_angle), self.cfg.max_steering_angle)
        return speed, steer

    # ---------------------------------------------------------------- commands
    def command(self, cmd: str, now: float) -> tuple[bool, str]:
        """Operator command: ARM_AUTONOMOUS, ARM_MANUAL, DISARM, ESTOP, RESET."""
        cmd = cmd.upper()
        inputs = self._last_inputs
        if cmd == "ESTOP":
            self._latched_reason = "OPERATOR_ESTOP"
            self._transition(State.EMERGENCY_STOP, now, "OPERATOR_ESTOP")
            return True, "EMERGENCY_STOP latched"
        if cmd == "RESET":
            if self.state == State.EMERGENCY_STOP:
                self._latched_reason = ""
                self._transition(State.DISARMED, now, "RESET_FROM_ESTOP")
                return True, "E-stop reset -> DISARMED (re-arm required)"
            if self.state == State.SENSOR_FAULT:
                stale = self.stale_sensors(inputs) if inputs else ["unknown"]
                if stale:
                    return False, f"cannot reset: still stale {stale}"
                self._latched_reason = ""
                self._transition(State.DISARMED, now, "RESET_FROM_SENSOR_FAULT")
                return True, "sensor fault reset -> DISARMED (re-arm required)"
            return False, f"nothing to reset in {self.state.value}"
        if cmd == "DISARM":
            if self.state in (State.EMERGENCY_STOP, State.SENSOR_FAULT):
                return False, f"{self.state.value} is latched; use RESET"
            self._transition(State.DISARMED, now, "OPERATOR_DISARM")
            return True, "DISARMED"
        if cmd in ("ARM_AUTONOMOUS", "ARM_MANUAL"):
            if self.state not in (State.DISARMED, State.MANUAL_SIM, State.AUTONOMOUS_SIM):
                return False, f"cannot arm from {self.state.value}"
            if inputs is None:
                return False, "no sensor data received yet"
            stale = self.stale_sensors(inputs)
            if stale:
                return False, f"cannot arm: stale sensors {stale}"
            target = State.AUTONOMOUS_SIM if cmd == "ARM_AUTONOMOUS" else State.MANUAL_SIM
            if target == State.AUTONOMOUS_SIM:
                ok, why = self.localization_ok(inputs)
                if not ok:
                    return False, f"cannot arm autonomous: {why}"
            self._transition(target, now, f"OPERATOR_{cmd}")
            self._resume_state = target
            return True, target.value
        return False, f"unknown command {cmd!r}"

    # -------------------------------------------------------------------- tick
    def step(self, inputs: Inputs) -> Output:
        now = inputs.now
        self._last_inputs = inputs
        self._last_now = now
        reasons: list[str] = []

        # 1) latched states
        if self.state in (State.EMERGENCY_STOP, State.SENSOR_FAULT):
            return self._stopped(inputs, [self._latched_reason or self.state.value])

        # 2) stale critical sensors while active -> latched SENSOR_FAULT
        stale = self.stale_sensors(inputs)
        if stale and self.state in ACTIVE_STATES:
            reason = "STALE:" + ",".join(stale)
            self._latched_reason = reason
            self._transition(State.SENSOR_FAULT, now, reason)
            return self._stopped(inputs, [reason])
        if self.state == State.DISARMED:
            return self._stopped(inputs, ["DISARMED"] + (["STALE:" + ",".join(stale)] if stale else []))

        # 3) protective conditions
        mode = self._resume_state if self.state == State.PROTECTIVE_STOP else self.state
        protective: list[str] = []
        if inputs.obstacle_in_stop_zone:
            protective.append(inputs.obstacle_reason or "OBSTACLE_IN_STOP_ZONE")
        if mode == State.AUTONOMOUS_SIM:
            ok, why = self.localization_ok(inputs)
            if not ok:
                protective.append(why)

        if protective:
            self._protective_clear_since = None
            if self.state != State.PROTECTIVE_STOP:
                self._resume_state = self.state
                self._transition(State.PROTECTIVE_STOP, now, ";".join(protective))
            reasons += protective
        elif self.state == State.PROTECTIVE_STOP:
            if self._protective_clear_since is None:
                self._protective_clear_since = now
            if now - self._protective_clear_since >= self.cfg.protective_clear_time:
                self._transition(self._resume_state, now, "PROTECTIVE_CONDITION_CLEARED")
                self._protective_clear_since = None
            else:
                reasons.append("CLEARING")

        req = inputs.autonomous_request if mode == State.AUTONOMOUS_SIM else inputs.manual_request
        fresh = self._fresh(req, now)

        if self.state == State.PROTECTIVE_STOP:
            # Speed forced to zero; steering may follow the request so the
            # planner can point the wheels towards a free direction while
            # stationary (steering a stopped vehicle does not move it).
            if fresh is not None:
                _, self._last_steering = self._clamp(fresh)
            return Output(self.state, 0.0, self._last_steering, True, reasons)

        if fresh is None:
            return Output(self.state, 0.0, self._last_steering, True, reasons, hold_reason="NO_FRESH_COMMAND")
        speed, steer = self._clamp(fresh)
        if inputs.speed_limit is not None and abs(speed) > inputs.speed_limit:
            speed = math.copysign(inputs.speed_limit, speed)
            reasons.append(inputs.speed_limit_reason or "SPEED_LIMITED")
        if mode == State.AUTONOMOUS_SIM and inputs.behavior_required:
            stale = inputs.behavior_stamp is None or now - inputs.behavior_stamp > self.cfg.behavior_timeout
            if stale or inputs.behavior_limit is None:
                return Output(self.state, 0.0, self._last_steering, True, reasons,
                              hold_reason="BEHAVIOR_RESTRICTION_STALE")
            limit = max(0.0, min(inputs.behavior_limit, self.cfg.max_speed))
            if limit <= 1e-3:
                self._last_steering = steer
                return Output(self.state, 0.0, steer, True, reasons,
                              hold_reason=f"BEHAVIOR_HOLD({inputs.behavior_reason})" if inputs.behavior_reason
                              else "BEHAVIOR_HOLD")
            if abs(speed) > limit:
                speed = math.copysign(limit, speed)
                reasons.append(f"BEHAVIOR_LIMIT({limit:.2f})")
        self._last_steering = steer
        return Output(self.state, speed, steer, False, reasons)

    def _stopped(self, inputs: Inputs, reasons: list[str]) -> Output:
        return Output(self.state, 0.0, self._last_steering, True, reasons)
