"""Typed model of config/dashboard_topics.yaml (the authoritative ROS interface map)."""
from __future__ import annotations

from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field

StreamKind = Literal[
    "clock", "odometry", "pose_cov", "scan", "image", "detections", "json_string", "string", "imu", "gnss",
    "range", "path", "nav_feedback", "goal_status", "bool", "float", "diagnostics",
    "behavior_state", "local_plan", "tracked_obstacles", "route_state",
]
QosName = Literal["reliable", "best_effort", "transient_local", "sensor"]
SafetyCommand = Literal["arm", "disarm", "estop", "reset_estop"]

ROS_NAME_PATTERN = r"^/[A-Za-z0-9_/]+$"
ROS_TYPE_PATTERN = r"^[a-z0-9_]+/(msg|srv|action)/[A-Za-z0-9_]+$"


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, populate_by_name=True)


class StreamSpec(_Strict):
    topic: str = Field(pattern=ROS_NAME_PATTERN)
    type_name: str = Field(alias="type", pattern=ROS_TYPE_PATTERN)
    kind: StreamKind
    qos: QosName
    stale_after_s: float = Field(ge=0.0, description="0 = event-driven stream, never reported stale")


class ServiceSpec(_Strict):
    name: str = Field(pattern=ROS_NAME_PATTERN)
    type_name: Literal["std_srvs/srv/Trigger"] = Field(alias="type")


class ActionSpec(_Strict):
    name: str = Field(pattern=ROS_NAME_PATTERN)
    type_name: Literal["nav2_msgs/action/NavigateToPose"] = Field(alias="type")
    frame: str


class Frames(_Strict):
    map: str
    odom: str
    base: str
    laser: str


class Peers(_Strict):
    required_nodes: list[str]
    optional_nodes: list[str] = []


class TfSpec(_Strict):
    topics: list[str]
    stale_after_s: float = Field(gt=0.0)


class Assets(_Strict):
    geojson: str
    occupancy_map_yaml: str
    keepout_mask_yaml: str
    waypoints: str
    scenarios: str
    vehicle: str
    sensors: str
    safety: str


class Results(_Strict):
    sources: dict[str, str]
    scenario_timeout_s: float = Field(gt=0.0)


class NavigationCfg(_Strict):
    goal_clearance_radius_m: float = Field(ge=0.0, le=5.0)
    max_goal_distance_m: float = Field(gt=0.0)


class TelemetryCfg(_Strict):
    broadcast_hz: float = Field(gt=0.0, le=50.0)
    scan_hz: float = Field(gt=0.0, le=20.0)
    camera_hz: float = Field(gt=0.0, le=15.0)
    camera_max_width: int = Field(ge=64, le=1920)
    jpeg_quality: int = Field(ge=20, le=95)
    max_jpeg_bytes: int = Field(ge=16_384, le=2_000_000)
    plan_max_points: int = Field(ge=10, le=5000)
    scan_max_points: int = Field(ge=10, le=5000)
    history_events: int = Field(ge=10, le=10_000)


class InterfaceConfig(_Strict):
    version: Literal[1]
    frames: Frames
    peers: Peers
    streams: dict[str, StreamSpec]
    tf: TfSpec
    services: dict[SafetyCommand, ServiceSpec]
    actions: dict[Literal["navigate_to_pose"], ActionSpec]
    assets: Assets
    results: Results
    navigation: NavigationCfg
    telemetry: TelemetryCfg

    def ultrasonic_streams(self) -> list[str]:
        return [name for name, s in self.streams.items() if s.kind == "range"]


def load_interface_config(path: Path) -> InterfaceConfig:
    """Load and validate the interface map. Raises on unknown keys or malformed names."""
    data = yaml.safe_load(path.read_text())
    return InterfaceConfig.model_validate(data)
