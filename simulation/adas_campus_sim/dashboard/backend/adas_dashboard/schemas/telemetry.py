"""Live telemetry models (REST responses and WebSocket messages).

Every live value is nullable: ``None`` means "not received / not available"
and is shown as such by the UI. The backend never substitutes defaults for
missing simulator data.
"""
from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

from .scenarios import ScenarioRunStatus

StreamStatus = Literal["ok", "stale", "missing"]
EventLevel = Literal["info", "warn", "error"]
EventSource = Literal["safety", "navigation", "scenario", "ros", "stream", "backend", "perception"]


class StreamHealth(BaseModel):
    name: str
    topic: str
    status: StreamStatus
    age_s: float | None = Field(description="wall-clock seconds since the last message was received")
    source_stamp: float | None = Field(description="header stamp of the last message (simulation time, s)")
    rate_hz: float | None
    stale_after_s: float
    message_count: int


class Pose2D(BaseModel):
    x: float
    y: float
    yaw: float
    frame: str
    stamp: float | None = None


class RosStatus(BaseModel):
    state: Literal["unavailable", "starting", "no_peers", "connected"]
    detail: str
    node_name: str | None
    peers_present: list[str]
    peers_missing: list[str]
    graph_node_count: int


class GazeboStatus(BaseModel):
    connected: bool
    sim_time_s: float | None
    detail: str


class VehicleState(BaseModel):
    pose_map: Pose2D | None
    pose_odom: Pose2D | None
    speed_mps: float | None
    yaw_rate_rps: float | None
    wheel_speed_mps: float | None
    steering_angle_rad: float | None
    steering_command_rad: float | None
    throttle: float | None
    brake: float | None
    speed_command_mps: float | None
    localization_std_m: float | None
    localization_yaw_std_rad: float | None
    localization_ok: bool | None
    localization_threshold_m: float


class SafetyState(BaseModel):
    state: str | None
    stop_active: bool | None
    reasons: list[str]
    hold_reason: str
    obstacle_distance_m: float | None
    localization_std_m: float | None
    commanded_speed_mps: float | None
    measured_speed_mps: float | None
    sensor_age_s: dict[str, float | None]
    ultrasonic_m: dict[str, float]
    event_count: int | None
    status_stamp: float | None
    services_ready: dict[str, bool]


NavStatus = Literal["unavailable", "idle", "accepted", "executing", "canceling", "succeeded", "canceled", "aborted",
                    "unknown"]


class NavGoal(BaseModel):
    goal_id: str | None
    x: float
    y: float
    yaw: float
    waypoint: str | None
    sent_wall_time: float


class NavFeedback(BaseModel):
    goal_id: str | None
    distance_remaining_m: float
    eta_s: float
    navigation_time_s: float
    recoveries: int
    current_pose: Pose2D | None


class NavResult(BaseModel):
    goal_id: str | None
    status: NavStatus
    wall_time: float


class NavigationState(BaseModel):
    action_server_ready: bool
    nav2_active: bool | None
    nav2_detail: str
    status: NavStatus
    active_goal_id: str | None
    dashboard_goal: NavGoal | None
    feedback: NavFeedback | None
    plan_points: int
    plan_length_m: float | None
    last_result: NavResult | None


class Detection(BaseModel):
    class_name: str
    score: float
    cx: float
    cy: float
    width: float
    height: float


class PerceptionState(BaseModel):
    available: bool | None
    reason: str
    model_name: str | None
    task: str | None
    num_classes: int | None
    class_names: list[str]
    frames_processed: int | None
    last_inference_ms: float | None
    detections: list[Detection]
    detections_stamp: float | None
    detection_frame: str | None
    note: str


class UltrasonicReading(BaseModel):
    name: str
    range_m: float | None
    no_echo: bool
    min_range_m: float | None
    max_range_m: float | None
    stamp: float | None


class ImuReading(BaseModel):
    roll: float
    pitch: float
    yaw: float
    angular_velocity_z: float
    linear_acceleration: tuple[float, float, float]
    frame: str
    stamp: float | None


class GnssReading(BaseModel):
    latitude: float
    longitude: float
    altitude: float
    status: int
    status_text: str
    horizontal_std_m: float | None
    placeholder_datum: bool
    frame: str
    stamp: float | None


class ScanSummary(BaseModel):
    frame: str
    n_beams: int
    n_valid: int
    min_range_m: float | None
    angle_min: float
    angle_max: float
    range_max: float
    stamp: float | None


class DiagnosticEntry(BaseModel):
    name: str
    level: Literal["OK", "WARN", "ERROR", "STALE"]
    message: str
    hardware_id: str


class SensorsState(BaseModel):
    imu: ImuReading | None
    gnss: GnssReading | None
    ultrasonic: list[UltrasonicReading]
    scan: ScanSummary | None
    diagnostics: list[DiagnosticEntry]
    camera_available: bool
    camera_annotated_available: bool


class TimelineEvent(BaseModel):
    seq: int
    wall_time: float
    level: EventLevel
    source: EventSource
    message: str


class TelemetrySnapshot(BaseModel):
    type: Literal["telemetry"] = "telemetry"
    seq: int
    server_time: float
    mode: Literal["live"] = "live"
    simulation_only: Literal[True] = True
    notice: str
    ros: RosStatus
    gazebo: GazeboStatus
    vehicle: VehicleState
    safety: SafetyState
    navigation: NavigationState
    perception: PerceptionState
    sensors: SensorsState
    streams: list[StreamHealth]
    scenario: ScenarioRunStatus


# ---------------------------------------------------------------- WebSocket-only messages
class ScanMessage(BaseModel):
    type: Literal["scan"] = "scan"
    seq: int
    stamp: float | None
    frame: str = Field(description="'map' when TF was available, else the laser frame")
    points: list[tuple[float, float]]
    laser_pose: Pose2D | None
    range_max: float


class CameraMessage(BaseModel):
    type: Literal["camera"] = "camera"
    stream: Literal["camera", "camera_annotated"]
    topic: str
    seq: int
    stamp: float | None
    width: int
    height: int
    jpeg_base64: str


class PlanMessage(BaseModel):
    type: Literal["plan"] = "plan"
    seq: int
    stamp: float | None
    frame: str
    points: list[tuple[float, float]]
    length_m: float


class EventMessage(BaseModel):
    type: Literal["event"] = "event"
    event: TimelineEvent


class HelloMessage(BaseModel):
    type: Literal["hello"] = "hello"
    server_version: str
    interface_version: int
    simulation_only: Literal[True] = True
    notice: str


class PongMessage(BaseModel):
    type: Literal["pong"] = "pong"
    nonce: str | None
    server_time: float


class ErrorMessage(BaseModel):
    type: Literal["error"] = "error"
    message: str


class ClientMessage(BaseModel):
    """The only message a browser may send over the WebSocket (commands go through validated REST calls)."""

    model_config = ConfigDict(extra="forbid")
    type: Literal["ping"]
    nonce: str | None = Field(default=None, max_length=64)
