"""Fixed-rate telemetry fan-out from the StateStore to WebSocket clients.

Runs on the event loop. Every tick it serialises one snapshot (broadcast_hz),
and - only when new data arrived and the per-type rate allows - a LiDAR scan
(scan_hz), camera JPEGs (camera_hz), the Nav2 plan and new timeline events.
It also turns stream-health transitions into timeline events.
"""
from __future__ import annotations

import asyncio
import base64
import logging
import time

from .. import SIMULATION_NOTICE, __version__
from ..config.interfaces import InterfaceConfig
from ..schemas.telemetry import (
    BehaviorGeometryMessage,
    CameraMessage,
    CandidatePath,
    EventMessage,
    HelloMessage,
    PlanMessage,
    Pose2D,
    ScanMessage,
    StreamStatus,
    TrackGeometry,
)
from ..state_store import StateStore, frame_key
from ..websocket_manager import Client, WebSocketManager
from .telemetry_builder import TelemetryBuilder

log = logging.getLogger("adas_dashboard.broadcaster")

IMAGE_STREAMS = ("camera", "camera_annotated")
BEHAVIOR_GEOMETRY_HZ = 2.0
BEHAVIOR_GEOMETRY_STREAMS = ("local_plan", "tracked_obstacles", "route_state")


class TelemetryBroadcaster:
    def __init__(self, cfg: InterfaceConfig, store: StateStore, builder: TelemetryBuilder,
                 manager: WebSocketManager) -> None:
        self._cfg = cfg
        self._store = store
        self._builder = builder
        self._manager = manager
        self._t = cfg.telemetry
        self._sent_seq: dict[str, int] = {}
        self._last_sent: dict[str, float] = {}
        self._last_event_seq = 0
        self._health: dict[str, StreamStatus] = {}
        self.ticks = 0

    # ----------------------------------------------------------- messages
    def scan_message(self) -> str | None:
        rec = self._store.record("scan")
        if rec is None or rec.value is None or not self._store.is_fresh("scan"):
            return None
        v = rec.value
        pose = Pose2D(**v["laser_pose"]) if v.get("laser_pose") else None
        return ScanMessage(seq=rec.seq, stamp=rec.source_stamp, frame=v["points_frame"], points=v["points"],
                           laser_pose=pose, range_max=v["range_max"] or 0.0).model_dump_json()

    def camera_message(self, stream: str) -> str | None:
        rec = self._store.record(frame_key(stream))
        if rec is None or rec.value is None or not self._store.is_fresh(stream):
            return None
        v = rec.value
        return CameraMessage(stream=stream, topic=v["topic"], seq=rec.seq,
                             stamp=rec.source_stamp, width=v["width"], height=v["height"],
                             jpeg_base64=base64.b64encode(v["jpeg"]).decode()).model_dump_json()

    def plan_message(self) -> str | None:
        rec = self._store.record("plan")
        if rec is None or rec.value is None:
            return None
        v = rec.value
        return PlanMessage(seq=rec.seq, stamp=rec.source_stamp, frame=v["frame"], points=v["points"],
                           length_m=v["length_m"]).model_dump_json()

    def behavior_geometry_message(self) -> str | None:
        """Candidates, tracks and the original route - only from fresh streams (never stale geometry)."""
        plan = self._store.value("local_plan") if self._store.is_fresh("local_plan") else None
        tracks = self._store.value("tracked_obstacles") if self._store.is_fresh("tracked_obstacles") else None
        route = self._store.value("route_state") if self._store.is_fresh("route_state") else None
        b = self._store.value("behavior_state") if self._store.is_fresh("behavior_state") else None
        if plan is None and tracks is None and route is None:
            return None
        primary = b.get("primary_obstacle_id") if b else None
        seq = sum(self._store.seq(k) for k in ("local_plan", "tracked_obstacles", "route_state"))
        return BehaviorGeometryMessage(
            seq=seq, frame="map",
            original_route=route["original_route"] if route and route["has_route"] else [],
            candidates=[CandidatePath(**c) for c in (plan or {}).get("candidates", []) if c["points"]],
            tracks=[TrackGeometry(id=o["id"], semantic_class=o["semantic_class"], x=o["x"], y=o["y"],
                                  radius=o["radius"], predicted=o["predicted"], person_possible=o["person_possible"],
                                  primary=o["id"] == primary) for o in (tracks or {}).get("obstacles", [])],
        ).model_dump_json()

    def initial_messages(self) -> list[str]:
        """Sent to a newly connected client: hello, current snapshot, current plan, recent events.

        The plan is event-driven (it may not change for minutes), so a new client needs the current one.
        Scans are not included: the next one arrives within 1/scan_hz and would otherwise be duplicated.
        """
        out = [HelloMessage(server_version=__version__, interface_version=self._cfg.version,
                            notice=SIMULATION_NOTICE).model_dump_json(),
               self._builder.snapshot().model_dump_json()]
        plan = self.plan_message()
        if plan:
            out.append(plan)
        geo = self.behavior_geometry_message()
        if geo:
            out.append(geo)
        out += [EventMessage(event=e).model_dump_json() for e in self._store.recent_events(50)]
        return out

    def greet(self, client: Client) -> None:
        for m in self.initial_messages():
            self._manager.enqueue(client, m)

    # ----------------------------------------------------------- loop
    def _due(self, key: str, hz: float, now: float) -> bool:
        return now - self._last_sent.get(key, -1e9) >= 1.0 / hz

    def _new(self, key: str) -> bool:
        return self._store.seq(key) != self._sent_seq.get(key, 0)

    def _track_health(self) -> None:
        for h in self._store.all_health():
            prev = self._health.get(h.name)
            self._health[h.name] = h.status
            if prev is None or prev == h.status or (prev == "missing" and h.status != "ok"):
                continue
            if h.status == "ok":
                self._store.add_event("info", "stream", f"{h.topic} receiving ({h.name})")
            elif h.status == "stale":
                self._store.add_event("warn", "stream", f"{h.topic} STALE — no message for {h.age_s:.1f} s")

    def tick(self) -> None:
        now = time.monotonic()
        self.ticks += 1
        self._track_health()
        if self._manager.count == 0:
            self._last_event_seq = self._store.last_event_seq
            return
        self._manager.broadcast(self._builder.snapshot().model_dump_json())
        if self._new("scan") and self._due("scan", self._t.scan_hz, now):
            msg = self.scan_message()
            self._sent_seq["scan"] = self._store.seq("scan")
            self._last_sent["scan"] = now
            if msg:
                self._manager.broadcast(msg)
        for stream in IMAGE_STREAMS:
            key = frame_key(stream)
            if self._new(key) and self._due(key, self._t.camera_hz, now):
                msg = self.camera_message(stream)
                self._sent_seq[key] = self._store.seq(key)
                self._last_sent[key] = now
                if msg:
                    self._manager.broadcast(msg)
        if self._new("plan"):
            self._sent_seq["plan"] = self._store.seq("plan")
            msg = self.plan_message()
            if msg:
                self._manager.broadcast(msg)
        if any(self._new(k) for k in BEHAVIOR_GEOMETRY_STREAMS) and self._due("behavior_geometry",
                                                                              BEHAVIOR_GEOMETRY_HZ, now):
            for k in BEHAVIOR_GEOMETRY_STREAMS:
                self._sent_seq[k] = self._store.seq(k)
            self._last_sent["behavior_geometry"] = now
            msg = self.behavior_geometry_message()
            if msg:
                self._manager.broadcast(msg)
        for ev in self._store.events_since(self._last_event_seq):
            self._manager.broadcast(EventMessage(event=ev).model_dump_json())
            self._last_event_seq = ev.seq

    async def run(self) -> None:
        period = 1.0 / self._t.broadcast_hz
        log.info("broadcaster running", extra={"hz": self._t.broadcast_hz})
        while True:
            started = time.monotonic()
            try:
                self.tick()
            except Exception:
                log.exception("broadcast tick failed")
            await asyncio.sleep(max(0.0, period - (time.monotonic() - started)))
