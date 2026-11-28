"""Application context shared by the routers."""
from __future__ import annotations

from dataclasses import dataclass

from fastapi import Request, WebSocket

from ..config.interfaces import InterfaceConfig
from ..config.settings import Settings
from ..ros_executor import Gateway
from ..services.map_service import MapService
from ..services.navigation_service import NavigationService
from ..services.results_service import ResultsService
from ..services.safety_service import SafetyService
from ..services.scenario_service import ScenarioService
from ..services.telemetry_broadcaster import TelemetryBroadcaster
from ..services.telemetry_builder import TelemetryBuilder
from ..state_store import StateStore
from ..websocket_manager import WebSocketManager


@dataclass
class AppContext:
    settings: Settings
    cfg: InterfaceConfig
    store: StateStore
    gateway: Gateway
    maps: MapService
    navigation: NavigationService
    safety: SafetyService
    results: ResultsService
    scenarios: ScenarioService
    builder: TelemetryBuilder
    manager: WebSocketManager
    broadcaster: TelemetryBroadcaster
    started_at: float

    @property
    def frontend_served(self) -> bool:
        return (self.settings.frontend_dist_path / "index.html").is_file()


def get_ctx(request: Request) -> AppContext:
    ctx: AppContext = request.app.state.ctx
    return ctx


def get_ws_ctx(websocket: WebSocket) -> AppContext:
    ctx: AppContext = websocket.app.state.ctx
    return ctx
