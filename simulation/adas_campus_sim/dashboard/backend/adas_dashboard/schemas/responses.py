"""REST response envelopes for the status endpoints."""
from __future__ import annotations

from pydantic import BaseModel

from .telemetry import (
    GazeboStatus,
    NavigationState,
    PlanMessage,
    RosStatus,
    SafetyState,
    SensorsState,
    StreamHealth,
    TimelineEvent,
    VehicleState,
)


class VehicleStatusResponse(BaseModel):
    ros: RosStatus
    vehicle: VehicleState
    health: list[StreamHealth]


class SensorsStatusResponse(BaseModel):
    ros: RosStatus
    gazebo: GazeboStatus
    sensors: SensorsState
    health: list[StreamHealth]


class NavigationStatusResponse(BaseModel):
    ros: RosStatus
    navigation: NavigationState
    plan: PlanMessage | None


class SafetyStatusResponse(BaseModel):
    ros: RosStatus
    safety: SafetyState
    services: dict[str, str]


class EventsResponse(BaseModel):
    events: list[TimelineEvent]
