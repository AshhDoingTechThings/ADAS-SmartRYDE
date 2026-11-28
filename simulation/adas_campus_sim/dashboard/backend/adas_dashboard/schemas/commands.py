"""Operator command models (navigation goals and safety supervisor services)."""
from __future__ import annotations

import math
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

from ..config.interfaces import SafetyCommand


class SafetyCommandRequest(BaseModel):
    """Body of POST /api/safety/*. ``confirm`` must be true for commands that enable motion (arm, reset)."""

    model_config = ConfigDict(extra="forbid")
    confirm: bool = False


class SafetyCommandResult(BaseModel):
    command: SafetyCommand
    service: str
    called: bool = Field(description="false if the request never reached the service")
    success: bool
    message: str
    wall_time: float


class NavGoalRequest(BaseModel):
    """Either a configured waypoint name or an explicit map-frame pose."""

    model_config = ConfigDict(extra="forbid")
    waypoint: str | None = Field(default=None, pattern=r"^[A-Z0-9_]{1,64}$")
    x: float | None = None
    y: float | None = None
    yaw: float = Field(default=0.0, ge=-2 * math.pi, le=2 * math.pi)
    confirm: bool = False

    @model_validator(mode="after")
    def _one_target(self) -> NavGoalRequest:
        has_xy = self.x is not None or self.y is not None
        if self.waypoint is not None and has_xy:
            raise ValueError("give either 'waypoint' or 'x'/'y', not both")
        if self.waypoint is None:
            if self.x is None or self.y is None:
                raise ValueError("'x' and 'y' are both required when no waypoint is given")
            if not (math.isfinite(self.x) and math.isfinite(self.y)):
                raise ValueError("'x' and 'y' must be finite numbers")
        return self


class GoalValidation(BaseModel):
    valid: bool
    reason: str
    x: float | None
    y: float | None
    yaw: float | None
    waypoint: str | None
    frame: str


class NavGoalResult(BaseModel):
    accepted: bool
    goal_id: str | None
    message: str
    validation: GoalValidation


class NavCancelRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    confirm: bool = False


class NavCancelResult(BaseModel):
    success: bool
    message: str


class CommandError(BaseModel):
    detail: str
    kind: Literal["validation", "unavailable", "conflict", "confirmation_required", "internal"] = "validation"
