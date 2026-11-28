"""WS /ws/live - server-push telemetry stream."""
from __future__ import annotations

import logging

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from .deps import get_ws_ctx

router = APIRouter(tags=["live"])
log = logging.getLogger("adas_dashboard.ws")


@router.websocket("/ws/live")
async def live(websocket: WebSocket) -> None:
    ctx = get_ws_ctx(websocket)
    origin = websocket.headers.get("origin")
    host = websocket.headers.get("host")
    host_name = (host or "").rsplit(":", 1)[0]
    if host_name not in ctx.settings.allowed_hosts or not ctx.settings.origin_allowed(origin, host):
        log.warning("ws rejected", extra={"origin": origin, "host": host})
        await websocket.close(code=1008, reason="origin not allowed")
        return
    client = await ctx.manager.connect(websocket)
    if client is None:
        return
    ctx.broadcaster.greet(client)
    try:
        while True:
            raw = await websocket.receive_text()
            try:
                reply = ctx.manager.handle_incoming(client, raw)
            except ValueError:
                await websocket.close(code=1008, reason="too many invalid messages")
                break
            if reply is not None:
                ctx.manager.enqueue(client, reply)
    except WebSocketDisconnect:
        pass
    except RuntimeError as exc:               # receive after close
        log.info("ws receive ended", extra={"client": client.id, "error": str(exc)})
    finally:
        await ctx.manager.disconnect(client)
