"""Scenario Lab: allow-listed scenario runs and report inspection."""
from __future__ import annotations

from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Path, Query

from ..schemas.scenarios import (
    ReportSummary,
    RunLog,
    ScenarioCatalog,
    ScenarioReport,
    ScenarioRunStatus,
    ScenarioStartRequest,
    ScenarioStopRequest,
)
from ..services.results_service import ReportNotFound
from ..services.scenario_service import ScenarioError
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api/scenarios", tags=["scenarios"])
Ctx = Annotated[AppContext, Depends(get_ctx)]
Name = Annotated[str, Path(pattern=r"^[a-z0-9_]{1,64}$")]
STATUS = {"not_found": 404, "conflict": 409, "unavailable": 503, "validation": 422}


def _http(exc: ScenarioError) -> HTTPException:
    return HTTPException(STATUS.get(exc.kind, 400), str(exc))


@router.get("", response_model=ScenarioCatalog)
def catalog(ctx: Ctx) -> ScenarioCatalog:
    return ScenarioCatalog(scenarios=ctx.scenarios.catalog, run=ctx.scenarios.status(),
                           result_sources=ctx.results.source_names)


@router.post("/{scenario_name}/start", response_model=ScenarioRunStatus)
async def start(ctx: Ctx, scenario_name: Name, req: ScenarioStartRequest) -> ScenarioRunStatus:
    if scenario_name not in ctx.scenarios.allowlist:
        raise HTTPException(404, f"scenario {scenario_name!r} is not in the allowlist")
    if not req.confirm:
        raise HTTPException(428, "confirm=true is required to start a scenario (it launches Gazebo and arms the "
                                 "simulated cart)")
    try:
        return await ctx.scenarios.start(scenario_name, gui=req.gui)
    except ScenarioError as exc:
        raise _http(exc) from exc


@router.post("/{scenario_name}/stop", response_model=ScenarioRunStatus)
async def stop(ctx: Ctx, scenario_name: Name, _req: ScenarioStopRequest) -> ScenarioRunStatus:
    if scenario_name not in ctx.scenarios.allowlist:
        raise HTTPException(404, f"scenario {scenario_name!r} is not in the allowlist")
    current = ctx.scenarios.status()
    if current.scenario != scenario_name or not ctx.scenarios.active:
        raise HTTPException(409, f"scenario {scenario_name!r} is not running")
    try:
        return await ctx.scenarios.stop()
    except ScenarioError as exc:
        raise _http(exc) from exc


@router.get("/runs/current/log", response_model=RunLog)
def current_log(ctx: Ctx, lines: Annotated[int, Query(ge=1, le=1000)] = 200) -> RunLog:
    return ctx.scenarios.log_tail(lines)


@router.get("/results", response_model=list[ReportSummary])
def results(ctx: Ctx) -> list[ReportSummary]:
    return ctx.results.list()


@router.get("/results/{source}/{report_id}", response_model=ScenarioReport)
def report(ctx: Ctx, source: Annotated[str, Path(pattern=r"^[A-Za-z0-9_.-]{1,64}$")],
           report_id: Annotated[str, Path(pattern=r"^[A-Za-z0-9_.-]{1,128}$")]) -> ScenarioReport:
    try:
        return ctx.results.get(source, report_id)
    except ReportNotFound as exc:
        raise HTTPException(404, str(exc)) from exc
