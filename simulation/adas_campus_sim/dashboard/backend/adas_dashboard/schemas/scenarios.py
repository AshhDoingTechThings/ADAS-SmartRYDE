"""Scenario Lab models."""
from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, ConfigDict

RunState = Literal["idle", "starting", "running", "stopping", "finished", "failed", "stopped"]


class ScenarioInfo(BaseModel):
    name: str
    number: str
    purpose: str
    expected: str
    start: str | None
    goal: str | None
    fault: str | None
    has_pedestrian: bool
    obstacle_count: int


class ScenarioRunStatus(BaseModel):
    state: RunState
    run_id: str | None
    scenario: str | None
    started_wall_time: float | None
    ended_wall_time: float | None
    exit_code: int | None
    pid: int | None
    passed: bool | None
    report_id: str | None
    message: str
    enabled: bool
    disabled_reason: str


class ScenarioCatalog(BaseModel):
    scenarios: list[ScenarioInfo]
    run: ScenarioRunStatus
    result_sources: list[str]


class ScenarioStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    confirm: bool = False
    gui: bool = False


class ScenarioStopRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    confirm: bool = False


class ReportSummary(BaseModel):
    source: str
    report_id: str
    scenario: str
    number: str | None
    passed: bool | None
    checks_passed: int
    checks_total: int
    sim_duration_s: float | None
    wall_duration_s: float | None
    file_time: str


class ReportCheck(BaseModel):
    name: str
    passed: bool
    value: Any = None
    threshold: Any = None
    note: str = ""


class ScenarioReport(BaseModel):
    """A scenario_runner JSON report, passed through with its known fields typed."""

    model_config = ConfigDict(extra="allow")
    summary: ReportSummary
    scenario: str
    purpose: str = ""
    expected: str = ""
    map: str = ""
    passed: bool | None = None
    start: dict[str, float] | None = None
    goal: dict[str, float] | None = None
    checks: list[ReportCheck] = []
    metrics: dict[str, Any] = {}
    ground_truth_trajectory: list[list[float]] = []
    obstacles: list[dict[str, Any]] = []
    last_plan: list[list[float]] = []
    state_transitions: list[list[Any]] = []
    log: list[str] = []


class RunLog(BaseModel):
    run_id: str | None
    lines: list[str]
    truncated: bool
