"""WebSocket: greeting, ping/pong, validation, origin check, capacity, cleanup, bounded queues."""
from __future__ import annotations

import asyncio
import json

import pytest
from conftest import ctx_of
from starlette.websockets import WebSocketDisconnect

from adas_dashboard.websocket_manager import Client, WebSocketManager


def _drain_until(ws, kind: str, limit: int = 200) -> dict:
    for _ in range(limit):
        m = ws.receive_json()
        if m["type"] == kind:
            return m
    raise AssertionError(f"no {kind} message")


def test_connect_receives_hello_and_snapshot(client):
    with client.websocket_connect("/ws/live") as ws:
        hello = ws.receive_json()
        assert hello["type"] == "hello" and hello["simulation_only"] is True
        snap = ws.receive_json()
        assert snap["type"] == "telemetry" and snap["mode"] == "live"


def test_ping_pong(client):
    with client.websocket_connect("/ws/live") as ws:
        ws.send_text(json.dumps({"type": "ping", "nonce": "n1"}))
        pong = _drain_until(ws, "pong")
        assert pong["nonce"] == "n1"


def test_invalid_messages_get_errors_then_disconnect(client):
    with client.websocket_connect("/ws/live") as ws:
        ws.send_text(json.dumps({"type": "cmd_vel", "linear": 1.0}))     # not accepted over WS
        err = _drain_until(ws, "error")
        assert "REST" in err["message"]
        for _ in range(4):
            ws.send_text("not json")
        with pytest.raises(WebSocketDisconnect):
            for _ in range(300):
                ws.receive_json()


def test_oversized_message_rejected(client):
    with client.websocket_connect("/ws/live") as ws:
        ws.send_text(json.dumps({"type": "ping", "nonce": "x" * 10_000}))
        err = _drain_until(ws, "error")
        assert "larger than" in err["message"]


def test_foreign_origin_rejected(client):
    headers = {"origin": "http://attacker.example"}
    with pytest.raises(WebSocketDisconnect) as exc, client.websocket_connect("/ws/live", headers=headers) as ws:
        ws.receive_json()
    assert exc.value.code == 1008


def test_disconnect_cleans_up(client):
    mgr = ctx_of(client).manager
    with client.websocket_connect("/ws/live") as ws:
        ws.receive_json()
        assert mgr.count == 1
    for _ in range(50):
        if mgr.count == 0:
            break
        asyncio.run(asyncio.sleep(0.01))
    assert mgr.count == 0


def test_capacity_limit(make_client, fake_gateway):
    c = make_client(fake_gateway, ws_max_clients=1)
    with c.websocket_connect("/ws/live") as first:
        first.receive_json()
        with pytest.raises(WebSocketDisconnect) as exc, c.websocket_connect("/ws/live") as second:
            second.receive_json()
        assert exc.value.code == 1013


def test_broadcast_tick_sends_snapshot(client):
    ctx = ctx_of(client)
    with client.websocket_connect("/ws/live") as ws:
        ws.receive_json()
        ws.receive_json()
        ctx.broadcaster.tick()
        assert _drain_until(ws, "telemetry")["seq"] >= 2


class _NullWs:
    async def send_text(self, _text: str) -> None:
        await asyncio.sleep(0)


def test_queue_is_bounded_and_drops_oldest():
    mgr = WebSocketManager(max_clients=2, queue_size=4, max_incoming_bytes=1024)
    client = Client(id=1, ws=_NullWs(), queue=asyncio.Queue(maxsize=4))  # type: ignore[arg-type]
    for i in range(10):
        mgr.enqueue(client, str(i))
    assert client.queue.qsize() == 4
    assert client.dropped == 6
    assert [client.queue.get_nowait() for _ in range(4)] == ["6", "7", "8", "9"]
