"""Safety supervisor commands through its existing std_srvs/Trigger services.

The dashboard never bypasses the supervisor: arming, disarming, E-stop and
reset are requests the supervisor may refuse (e.g. arming while E-stop is
latched). Its answer is returned verbatim.
"""
from __future__ import annotations

import logging
import time

from ..config.interfaces import InterfaceConfig, SafetyCommand
from ..ros_executor import Gateway
from ..schemas.commands import SafetyCommandResult
from ..state_store import StateStore

log = logging.getLogger("adas_dashboard.safety")

# Commands that can let the vehicle move need an explicit confirmation flag.
REQUIRES_CONFIRMATION: frozenset[SafetyCommand] = frozenset({"arm", "reset_estop"})


class ConfirmationRequired(Exception):
    pass


class SafetyService:
    def __init__(self, cfg: InterfaceConfig, gateway: Gateway, store: StateStore) -> None:
        self._cfg = cfg
        self._gateway = gateway
        self._store = store

    async def execute(self, command: SafetyCommand, confirmed: bool) -> SafetyCommandResult:
        service = self._cfg.services[command].name
        if command in REQUIRES_CONFIRMATION and not confirmed:
            raise ConfirmationRequired(f"'{command}' can enable vehicle motion and requires confirm=true")
        timeout = 3.0 if command == "estop" else 5.0
        out = await self._gateway.call_trigger(command, timeout)
        level = "info" if out.success else ("error" if command == "estop" else "warn")
        verdict = "OK" if out.success else ("REFUSED" if out.called else "FAILED")
        self._store.add_event(level, "safety", f"{service}: {verdict} — {out.message}")  # type: ignore[arg-type]
        log.info("safety command", extra={"command": command, "service": service, "called": out.called,
                                          "success": out.success, "detail": out.message})
        return SafetyCommandResult(command=command, service=service, called=out.called, success=out.success,
                                   message=out.message, wall_time=time.time())
