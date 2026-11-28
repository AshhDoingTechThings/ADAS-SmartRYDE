"""Health, capabilities, events and full snapshot."""
from __future__ import annotations

import time
from typing import Annotated

from fastapi import APIRouter, Depends, Query

from .. import SIMULATION_NOTICE, __version__
from ..schemas.responses import EventsResponse
from ..schemas.system import Capabilities, HealthResponse, InterfaceEntry
from ..schemas.telemetry import TelemetrySnapshot
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api", tags=["system"])
Ctx = Annotated[AppContext, Depends(get_ctx)]


@router.get("/health", response_model=HealthResponse)
def health(ctx: Ctx) -> HealthResponse:
    return HealthResponse(status="ok", version=__version__, server_time=time.time(),
                          uptime_s=round(time.time() - ctx.started_at, 1), ros=ctx.builder.ros(),
                          gazebo=ctx.builder.gazebo(), websocket_clients=ctx.manager.count,
                          frontend_served=ctx.frontend_served)


@router.get("/capabilities", response_model=Capabilities)
def capabilities(ctx: Ctx) -> Capabilities:
    cfg = ctx.cfg
    entries = [InterfaceEntry(key=k, name=s.topic, type_name=s.type_name, kind=s.kind, direction="subscribe",
                              stale_after_s=s.stale_after_s) for k, s in cfg.streams.items()]
    entries += [InterfaceEntry(key=f"tf:{t}", name=t, type_name="tf2_msgs/msg/TFMessage", kind="tf",
                               direction="subscribe", stale_after_s=cfg.tf.stale_after_s) for t in cfg.tf.topics]
    entries += [InterfaceEntry(key=k, name=s.name, type_name=s.type_name, kind="trigger", direction="service_call")
                for k, s in cfg.services.items()]
    entries += [InterfaceEntry(key=k, name=a.name, type_name=a.type_name, kind="action", direction="action_client")
                for k, a in cfg.actions.items()]
    runner_ok, runner_reason = ctx.scenarios.availability()
    t = cfg.telemetry
    return Capabilities(
        version=__version__, notice=SIMULATION_NOTICE, ros_available=ctx.gateway.available,
        ros_detail=ctx.gateway.detail, scenario_runner_available=runner_ok,
        scenario_runner_detail=runner_reason or "ready", replay_reports=len(ctx.results.list()),
        frontend_served=ctx.frontend_served, interfaces=entries, frames=cfg.frames.model_dump(),
        telemetry_rates_hz={"snapshot": t.broadcast_hz, "scan": t.scan_hz, "camera": t.camera_hz})


@router.get("/events", response_model=EventsResponse)
def events(ctx: Ctx, limit: Annotated[int, Query(ge=1, le=500)] = 100) -> EventsResponse:
    return EventsResponse(events=ctx.store.recent_events(limit))


@router.get("/telemetry/snapshot", response_model=TelemetrySnapshot)
def snapshot(ctx: Ctx) -> TelemetrySnapshot:
    return ctx.builder.snapshot()
