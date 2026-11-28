"""Runtime settings (environment variables, with safe loopback defaults)."""
from __future__ import annotations

import ipaddress
import os
from pathlib import Path

from pydantic import BaseModel, ConfigDict, Field, model_validator

_PACKAGE_DIR = Path(__file__).resolve().parents[1]          # .../dashboard/backend/adas_dashboard
DEFAULT_WORKSPACE = _PACKAGE_DIR.parents[2]                  # .../simulation/adas_campus_sim

DEFAULT_DEV_ORIGINS = ("http://127.0.0.1:5173", "http://localhost:5173")


def _is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


class Settings(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)

    workspace: Path = DEFAULT_WORKSPACE
    host: str = "127.0.0.1"
    port: int = Field(default=8765, ge=1024, le=65535)
    allow_remote: bool = False
    enable_ros: bool = True
    interface_config: Path | None = None
    frontend_dist: Path | None = None
    runtime_dir: Path | None = None
    cors_origins: tuple[str, ...] = DEFAULT_DEV_ORIGINS
    ws_max_clients: int = Field(default=8, ge=1, le=64)
    ws_queue_size: int = Field(default=64, ge=4, le=1024)
    ws_max_incoming_bytes: int = Field(default=4096, ge=256, le=65536)
    log_level: str = "INFO"

    @model_validator(mode="after")
    def _loopback_unless_explicit(self) -> Settings:
        if not _is_loopback(self.host) and not self.allow_remote:
            raise ValueError(
                f"refusing to listen on non-loopback host {self.host!r}: the dashboard can arm the simulated "
                "vehicle and must not be exposed to the network. Set ADAS_DASHBOARD_ALLOW_REMOTE=1 to override.")
        return self

    # Resolved paths ---------------------------------------------------------
    @property
    def interface_config_path(self) -> Path:
        return self.interface_config or self.workspace / "config" / "dashboard_topics.yaml"

    @property
    def frontend_dist_path(self) -> Path:
        return self.frontend_dist or self.workspace / "dashboard" / "frontend" / "dist"

    @property
    def runtime_path(self) -> Path:
        return self.runtime_dir or self.workspace / "dashboard" / "runtime"

    @property
    def allowed_hosts(self) -> set[str]:
        """Host header values accepted (DNS-rebinding protection)."""
        hosts = {"127.0.0.1", "localhost", "[::1]", "testserver"}
        if self.allow_remote:
            hosts.add(self.host)
        return hosts

    def origin_allowed(self, origin: str | None, host_header: str | None) -> bool:
        """Browser Origin check for WebSockets and state-changing requests."""
        if origin is None:
            return True                       # non-browser client (curl, tests); Host check still applies
        if origin in self.cors_origins:
            return True
        return host_header is not None and origin in (f"http://{host_header}", f"https://{host_header}")


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name)
    return default if raw is None else raw.strip().lower() in ("1", "true", "yes", "on")


def load_settings() -> Settings:
    """Build settings from ADAS_* environment variables."""
    ws = Path(os.environ.get("ADAS_SIM_WS", str(DEFAULT_WORKSPACE)))
    origins = os.environ.get("ADAS_DASHBOARD_CORS_ORIGINS")
    return Settings(
        workspace=ws,
        host=os.environ.get("ADAS_DASHBOARD_HOST", "127.0.0.1"),
        port=int(os.environ.get("ADAS_DASHBOARD_PORT", "8765")),
        allow_remote=_env_bool("ADAS_DASHBOARD_ALLOW_REMOTE", False),
        enable_ros=_env_bool("ADAS_DASHBOARD_ENABLE_ROS", True),
        runtime_dir=Path(os.environ["ADAS_DASHBOARD_RUNTIME_DIR"]) if "ADAS_DASHBOARD_RUNTIME_DIR" in os.environ
        else None,
        cors_origins=tuple(o.strip() for o in origins.split(",") if o.strip()) if origins else DEFAULT_DEV_ORIGINS,
        log_level=os.environ.get("ADAS_DASHBOARD_LOG_LEVEL", "INFO"),
    )
