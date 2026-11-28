"""Thread-safe latest-value store shared by the ROS executor and the asyncio server.

ROS callbacks (executor threads) only *write* here, under a short lock; they
never touch asyncio or a WebSocket. The telemetry broadcaster (event loop)
*reads* snapshots at a fixed rate. This keeps the ROS executor non-blocking
no matter how slow a browser is.

Health is computed from the wall-clock receipt time (``time.monotonic``):
never received -> ``missing``; older than the stream's ``stale_after_s`` ->
``stale``; event-driven streams (``stale_after_s == 0``) never go stale.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from .schemas.telemetry import EventLevel, EventSource, StreamHealth, TimelineEvent

_RATE_WINDOW = 20


def frame_key(stream: str) -> str:
    """Store key of the latest encoded JPEG of an image stream."""
    return f"frame:{stream}"


@dataclass
class Record:
    """Latest value of one stream plus receipt bookkeeping."""

    value: Any = None
    source_stamp: float | None = None
    last_receipt: float | None = None          # monotonic seconds
    count: int = 0
    seq: int = 0
    receipts: deque[float] = field(default_factory=lambda: deque(maxlen=_RATE_WINDOW))


@dataclass(frozen=True)
class StreamDef:
    name: str
    topic: str
    stale_after_s: float


class StateStore:
    def __init__(self, streams: list[StreamDef], max_events: int = 500,
                 clock: Callable[[], float] = time.monotonic, wall_clock: Callable[[], float] = time.time) -> None:
        self._lock = threading.Lock()
        self._clock = clock
        self._wall = wall_clock
        self._defs = {s.name: s for s in streams}
        self._records: dict[str, Record] = {s.name: Record() for s in streams}
        self._extra: dict[str, Record] = {}
        self._events: deque[TimelineEvent] = deque(maxlen=max_events)
        self._event_seq = 0

    # ------------------------------------------------------------------ writes
    def update(self, name: str, value: Any, source_stamp: float | None = None) -> int:
        """Store the latest value of a configured stream (or a derived 'extra' key). Returns its sequence."""
        now = self._clock()
        with self._lock:
            rec = self._records.get(name)
            if rec is None:
                rec = self._extra.setdefault(name, Record())
            rec.value = value
            rec.source_stamp = source_stamp
            rec.last_receipt = now
            rec.count += 1
            rec.seq += 1
            rec.receipts.append(now)
            return rec.seq

    def add_event(self, level: EventLevel, source: EventSource, message: str) -> TimelineEvent:
        with self._lock:
            self._event_seq += 1
            ev = TimelineEvent(seq=self._event_seq, wall_time=self._wall(), level=level, source=source,
                               message=message[:500])
            self._events.append(ev)
            return ev

    # ------------------------------------------------------------------- reads
    def value(self, name: str) -> Any:
        with self._lock:
            rec = self._records.get(name) or self._extra.get(name)
            return None if rec is None else rec.value

    def record(self, name: str) -> Record | None:
        """A shallow copy of the record (safe to read without the lock)."""
        with self._lock:
            rec = self._records.get(name) or self._extra.get(name)
            if rec is None:
                return None
            return Record(rec.value, rec.source_stamp, rec.last_receipt, rec.count, rec.seq, deque(rec.receipts))

    def seq(self, name: str) -> int:
        with self._lock:
            rec = self._records.get(name) or self._extra.get(name)
            return 0 if rec is None else rec.seq

    def age(self, name: str) -> float | None:
        with self._lock:
            rec = self._records.get(name) or self._extra.get(name)
            if rec is None or rec.last_receipt is None:
                return None
            return self._clock() - rec.last_receipt

    def fresh_value(self, name: str, max_age_s: float) -> Any:
        """The value only if it was received within ``max_age_s``; otherwise None (stale data is not live data)."""
        with self._lock:
            rec = self._records.get(name) or self._extra.get(name)
            if rec is None or rec.last_receipt is None:
                return None
            if max_age_s > 0 and self._clock() - rec.last_receipt > max_age_s:
                return None
            return rec.value

    def is_fresh(self, name: str) -> bool:
        return self.health(name).status == "ok"

    def health(self, name: str) -> StreamHealth:
        d = self._defs[name]
        with self._lock:
            rec = self._records[name]
            now = self._clock()
            if rec.last_receipt is None:
                status, age = "missing", None
            else:
                age = now - rec.last_receipt
                status = "stale" if d.stale_after_s > 0 and age > d.stale_after_s else "ok"
            rate = None
            if status == "ok" and len(rec.receipts) >= 2 and d.stale_after_s > 0:
                span = rec.receipts[-1] - rec.receipts[0]
                rate = (len(rec.receipts) - 1) / span if span > 0 else None
            return StreamHealth(name=name, topic=d.topic, status=status,
                                age_s=None if age is None else round(age, 3),
                                source_stamp=rec.source_stamp, rate_hz=None if rate is None else round(rate, 2),
                                stale_after_s=d.stale_after_s, message_count=rec.count)

    def all_health(self) -> list[StreamHealth]:
        return [self.health(n) for n in self._defs]

    def stream_names(self) -> list[str]:
        return list(self._defs)

    def events_since(self, seq: int) -> list[TimelineEvent]:
        with self._lock:
            return [e for e in self._events if e.seq > seq]

    def recent_events(self, limit: int = 100) -> list[TimelineEvent]:
        with self._lock:
            return list(self._events)[-limit:]

    @property
    def last_event_seq(self) -> int:
        with self._lock:
            return self._event_seq
