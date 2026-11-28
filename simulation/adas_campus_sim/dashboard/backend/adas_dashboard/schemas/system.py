"""Health, capabilities and map metadata models."""
from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel

from .telemetry import GazeboStatus, RosStatus


class HealthResponse(BaseModel):
    status: Literal["ok"]
    version: str
    server_time: float
    uptime_s: float
    simulation_only: Literal[True] = True
    hardware_outputs_enabled: Literal[False] = False
    ros: RosStatus
    gazebo: GazeboStatus
    websocket_clients: int
    frontend_served: bool


class InterfaceEntry(BaseModel):
    key: str
    name: str
    type_name: str
    kind: str
    direction: Literal["subscribe", "service_call", "action_client"]
    stale_after_s: float | None = None


class Capabilities(BaseModel):
    version: str
    simulation_only: Literal[True] = True
    hardware_outputs_enabled: Literal[False] = False
    notice: str
    ros_available: bool
    ros_detail: str
    scenario_runner_available: bool
    scenario_runner_detail: str
    replay_reports: int
    frontend_served: bool
    interfaces: list[InterfaceEntry]
    frames: dict[str, str]
    telemetry_rates_hz: dict[str, float]


class MapRaster(BaseModel):
    name: str
    url: str
    resolution: float
    origin_x: float
    origin_y: float
    width_px: int
    height_px: int
    width_m: float
    height_m: float
    description: str


class Waypoint(BaseModel):
    name: str
    x: float
    y: float
    yaw: float
    drivable: bool


class Route(BaseModel):
    name: str
    start: str
    goal: str


class VehicleGeometry(BaseModel):
    provisional: bool
    wheelbase: float
    body_length: float
    body_width: float
    rear_overhang: float
    track_front: float
    track_rear: float
    wheel_radius: float
    roof_height: float
    max_speed: float
    max_steering_angle_deg: float


class SensorMount(BaseModel):
    name: str
    x: float
    y: float
    z: float
    yaw: float


class SensorGeometry(BaseModel):
    lidar: SensorMount
    lidar_range_max: float
    lidar_angle_min: float
    lidar_angle_max: float
    camera: SensorMount
    camera_hfov_rad: float
    ultrasonic: list[SensorMount]
    ultrasonic_range_max: float
    ultrasonic_fov_rad: float


class Bounds(BaseModel):
    min_x: float
    min_y: float
    max_x: float
    max_y: float


class MapMetadata(BaseModel):
    frame: str
    title: str
    provisional: bool
    warning: str
    bounds: Bounds
    occupancy: MapRaster
    keepout: MapRaster
    waypoints: list[Waypoint]
    routes: list[Route]
    vehicle: VehicleGeometry
    sensors: SensorGeometry
    localization_max_std_m: float
    geojson: dict[str, Any]
