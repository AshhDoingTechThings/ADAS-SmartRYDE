"""WebSocket client registry with bounded, drop-oldest per-client queues.

Producers call :meth:`WebSocketManager.broadcast` (non-blocking). Each client
has its own sender task draining a bounded queue, so one slow browser cannot
stall the others, the broadcaster or the ROS executor. When a queue is full
the oldest message is dropped (telemetry is "latest wins").
"""
from __future__ import annotations

import asyncio
import contextlib
import itertools
import json
import logging
import time
from dataclasses import dataclass, field

from fastapi import WebSocket
from pydantic import ValidationError

from .schemas.telemetry import ClientMessage, ErrorMessage, PongMessage

log = logging.getLogger("adas_dashboard.ws")

MAX_INVALID_MESSAGES = 5


@dataclass
class Client:
    id: int
    ws: WebSocket
    queue: asyncio.Queue[str]
    connected_at: float = field(default_factory=time.time)
    sent: int = 0
    dropped: int = 0
    invalid: int = 0
    sender: asyncio.Task[None] | None = None


class WebSocketManager:
    def __init__(self, max_clients: int, queue_size: int, max_incoming_bytes: int) -> None:
        self.max_clients = max_clients
        self.queue_size = queue_size
        self.max_incoming_bytes = max_incoming_bytes
        self._clients: dict[int, Client] = {}
        self._ids = itertools.count(1)

    @property
    def count(self) -> int:
        return len(self._clients)

    async def connect(self, ws: WebSocket) -> Client | None:
        """Accept a socket; refuse (close 1013 'try again later') when at capacity."""
        await ws.accept()
        if len(self._clients) >= self.max_clients:
            await ws.close(code=1013, reason="too many dashboard clients")
            log.warning("ws refused: capacity", extra={"max_clients": self.max_clients})
            return None
        client = Client(id=next(self._ids), ws=ws, queue=asyncio.Queue(maxsize=self.queue_size))
        client.sender = asyncio.create_task(self._send_loop(client), name=f"ws-sender-{client.id}")
        self._clients[client.id] = client
        log.info("ws connected", extra={"client": client.id, "clients": len(self._clients)})
        return client

    async def disconnect(self, client: Client) -> None:
        if self._clients.pop(client.id, None) is None:
            return
        if client.sender is not None and client.sender is not asyncio.current_task():
            client.sender.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await client.sender
        with contextlib.suppress(Exception):
            await client.ws.close()
        log.info("ws disconnected", extra={"client": client.id, "sent": client.sent, "dropped": client.dropped,
                                           "clients": len(self._clients)})

    def enqueue(self, client: Client, text: str) -> None:
        try:
            client.queue.put_nowait(text)
        except asyncio.QueueFull:
            with contextlib.suppress(asyncio.QueueEmpty):
                client.queue.get_nowait()
            client.dropped += 1
            client.queue.put_nowait(text)

    def broadcast(self, text: str) -> None:
        for client in list(self._clients.values()):
            self.enqueue(client, text)

    async def _send_loop(self, client: Client) -> None:
        try:
            while True:
                text = await client.queue.get()
                await client.ws.send_text(text)
                client.sent += 1
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # socket closed under us
            log.info("ws send failed", extra={"client": client.id, "error": repr(exc)})
            self._clients.pop(client.id, None)

    def handle_incoming(self, client: Client, raw: str) -> str | None:
        """Validate one browser message. Returns a reply (JSON text) or None. Raises ValueError to disconnect."""
        if len(raw.encode()) > self.max_incoming_bytes:
            client.invalid += 1
            reply = ErrorMessage(message=f"message larger than {self.max_incoming_bytes} bytes").model_dump_json()
        else:
            try:
                msg = ClientMessage.model_validate(json.loads(raw))
            except (ValueError, ValidationError):
                client.invalid += 1
                reply = ErrorMessage(message="invalid message: only {\"type\": \"ping\"} is accepted; operator "
                                             "commands use the REST API").model_dump_json()
            else:
                return PongMessage(nonce=msg.nonce, server_time=time.time()).model_dump_json()
        if client.invalid >= MAX_INVALID_MESSAGES:
            raise ValueError("too many invalid messages")
        return reply

    def stats(self) -> list[dict[str, float | int]]:
        return [{"id": c.id, "connected_at": c.connected_at, "sent": c.sent, "dropped": c.dropped,
                 "queued": c.queue.qsize()} for c in self._clients.values()]

    async def close_all(self) -> None:
        for client in list(self._clients.values()):
            await self.disconnect(client)
