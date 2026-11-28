"""FastAPI application factory for ADAS-SmartRYDE Mission Control."""
from __future__ import annotations

import asyncio
import contextlib
import logging
import time
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from . import __version__
from .api import ROUTERS
from .api.deps import AppContext
from .config.interfaces import InterfaceConfig, load_interface_config
from .config.settings import Settings, load_settings
from .ros_executor import Gateway, RosGateway, UnavailableGateway
from .services.map_service import MapService
from .services.navigation_service import NavigationService
from .services.results_service import ResultsService
from .services.safety_service import SafetyService
from .services.scenario_service import ScenarioService
from .services.telemetry_broadcaster import TelemetryBroadcaster
from .services.telemetry_builder import TelemetryBuilder, stream_defs
from .state_store import StateStore
from .websocket_manager import WebSocketManager

log = logging.getLogger("adas_dashboard")

GatewayFactory = Callable[[InterfaceConfig, StateStore], Gateway]


def default_gateway_factory(settings: Settings) -> GatewayFactory:
    def make(cfg: InterfaceConfig, store: StateStore) -> Gateway:
        if not settings.enable_ros:
            return UnavailableGateway("ROS disabled (ADAS_DASHBOARD_ENABLE_ROS=0)")
        return RosGateway(cfg, store)
    return make


def build_context(settings: Settings, gateway_factory: GatewayFactory,
                  ros2_executable: Callable[[], str | None] | None = None) -> AppContext:
    cfg = load_interface_config(settings.interface_config_path)
    store = StateStore(stream_defs(cfg), max_events=cfg.telemetry.history_events)
    gateway = gateway_factory(cfg, store)
    maps = MapService(settings.workspace, cfg)
    results = ResultsService(settings.workspace, cfg, settings.runtime_path / "scenario_runs")
    kwargs = {"ros2_executable": ros2_executable} if ros2_executable is not None else {}
    scenarios = ScenarioService(settings.workspace, cfg, store, results, lambda: gateway.available,
                                settings.runtime_path, **kwargs)
    builder = TelemetryBuilder(cfg, store, gateway, scenarios.status, maps.localization_max_std)
    manager = WebSocketManager(settings.ws_max_clients, settings.ws_queue_size, settings.ws_max_incoming_bytes)
    return AppContext(settings=settings, cfg=cfg, store=store, gateway=gateway, maps=maps,
                      navigation=NavigationService(cfg, maps, gateway, store),
                      safety=SafetyService(cfg, gateway, store),
                      results=results, scenarios=scenarios, builder=builder, manager=manager,
                      broadcaster=TelemetryBroadcaster(cfg, store, builder, manager), started_at=time.time())


def create_app(settings: Settings | None = None, gateway_factory: GatewayFactory | None = None,
               run_broadcaster: bool = True, ros2_executable: Callable[[], str | None] | None = None) -> FastAPI:
    settings = settings or load_settings()
    factory = gateway_factory or default_gateway_factory(settings)

    @asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        ctx = build_context(settings, factory, ros2_executable)
        app.state.ctx = ctx
        ctx.gateway.start()
        ctx.store.add_event("info" if ctx.gateway.available else "warn", "backend",
                            f"Mission Control backend {__version__} started; ROS: {ctx.gateway.detail}")
        task = asyncio.create_task(ctx.broadcaster.run(), name="broadcaster") if run_broadcaster else None
        log.info("backend started", extra={"host": settings.host, "port": settings.port,
                                           "ros": ctx.gateway.available, "frontend": ctx.frontend_served})
        try:
            yield
        finally:
            if task is not None:
                task.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await task
            await ctx.scenarios.shutdown()
            await ctx.manager.close_all()
            ctx.gateway.stop()
            log.info("backend stopped")

    app = FastAPI(title="ADAS-SmartRYDE Mission Control API", version=__version__, lifespan=lifespan,
                  description="Local gateway to the ROS 2 / Gazebo simulation. SIMULATION ONLY — real hardware "
                              "outputs disabled.")
    app.add_middleware(CORSMiddleware, allow_origins=list(settings.cors_origins), allow_credentials=False,
                       allow_methods=["GET", "POST"], allow_headers=["Content-Type"])

    @app.middleware("http")
    async def host_and_origin_guard(request: Request, call_next: Callable[[Request], Awaitable[Response]]) -> Response:
        host = request.headers.get("host", "")
        if host.rsplit(":", 1)[0] not in settings.allowed_hosts:
            return JSONResponse({"detail": "invalid Host header"}, status_code=400)
        if request.method not in ("GET", "HEAD", "OPTIONS") and not settings.origin_allowed(
                request.headers.get("origin"), host):
            return JSONResponse({"detail": "cross-origin request refused"}, status_code=403)
        return await call_next(request)

    for router in ROUTERS:
        app.include_router(router)

    @app.exception_handler(Exception)
    async def unexpected(_request: Request, exc: Exception) -> JSONResponse:
        log.exception("unhandled error", exc_info=exc)
        return JSONResponse({"detail": "internal error (see backend log)", "kind": "internal"}, status_code=500)

    _mount_frontend(app, settings.frontend_dist_path)
    return app


def _mount_frontend(app: FastAPI, dist: Path) -> None:
    """Serve the production build (if present) with an SPA fallback that never shadows /api or /ws."""
    index = dist / "index.html"
    if (dist / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=dist / "assets"), name="assets")

    @app.get("/{path:path}", include_in_schema=False)
    def spa(path: str) -> FileResponse:
        if path.startswith(("api/", "ws/")) or not index.is_file():
            raise HTTPException(404, "not found" if index.is_file() else
                                "frontend not built: run 'npm run build' in dashboard/frontend, or use the Vite dev "
                                "server on http://127.0.0.1:5173")
        candidate = (dist / path).resolve()
        if path and candidate.is_file() and candidate.is_relative_to(dist.resolve()):
            return FileResponse(candidate)
        return FileResponse(index)
