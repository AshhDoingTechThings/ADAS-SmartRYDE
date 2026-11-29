"""Global route management (pure Python): destination, original route, route versions.

Nav2's planner_server (Smac Hybrid-A*, Dubins, R_min 3.2 m) computes the global path; this module
does not plan. It keeps the facts the behaviour layer needs and that Nav2 does not expose:

* destination_id  - increments when the navigation goal changes (end pose of the plan moves > tol)
* original route  - the first plan for that destination, frozen while local avoidance happens
* route_version   - increments on every new plan (replans) for the same destination
* destination_preserved - every replan still ends at the original destination
* deviation / progress along the original route
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np


def _cum(path: np.ndarray) -> np.ndarray:
    if len(path) < 2:
        return np.zeros(len(path))
    return np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1])))])


def project(path: np.ndarray, p: np.ndarray) -> tuple[float, float]:
    """(arc length, distance) of ``p`` projected onto the polyline."""
    if len(path) < 2:
        return 0.0, float(np.hypot(*(p - path[0]))) if len(path) else math.inf
    a, b = path[:-1], path[1:]
    d = b - a
    l2 = np.maximum((d ** 2).sum(1), 1e-12)
    t = np.clip(((p - a) * d).sum(1) / l2, 0.0, 1.0)
    proj = a + d * t[:, None]
    dist = np.hypot(*(p - proj).T)
    i = int(np.argmin(dist))
    return float(_cum(path)[i] + t[i] * math.sqrt(l2[i])), float(dist[i])


@dataclass
class RouteManagerConfig:
    same_destination_tol: float = 0.75     # m: plan end within this of the destination = same destination
    min_points: int = 3


@dataclass
class RouteStatus:
    has_route: bool = False
    destination_id: int = 0
    route_version: int = 0
    destination: Optional[tuple[float, float, float]] = None
    original: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    active: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    replan_count: int = 0
    last_replan_interval: float = 0.0
    route_length: float = 0.0
    distance_remaining: float = 0.0
    progress: float = 0.0
    deviation_from_original: float = 0.0
    active_route_max_deviation: float = 0.0
    destination_preserved: bool = True
    navigation_status: str = "IDLE"


class RouteManager:
    def __init__(self, cfg: RouteManagerConfig | None = None) -> None:
        self.cfg = cfg or RouteManagerConfig()
        self.st = RouteStatus()
        self._last_plan_t: Optional[float] = None
        self.events: list[tuple[float, str]] = []

    def on_plan(self, pts: np.ndarray, end_yaw: float, now: float) -> str:
        """Feed a new global plan; returns NEW_DESTINATION | REPLAN | IGNORED."""
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        if len(pts) < self.cfg.min_points:
            return "IGNORED"
        end = pts[-1]
        st = self.st
        same = st.destination is not None and math.hypot(end[0] - st.destination[0],
                                                         end[1] - st.destination[1]) <= self.cfg.same_destination_tol
        if not same:
            st.destination_id += 1
            st.destination = (float(end[0]), float(end[1]), float(end_yaw))
            st.original = pts.copy()
            st.route_length = float(_cum(pts)[-1])
            st.route_version = 1
            st.replan_count = 0
            st.last_replan_interval = 0.0
            st.destination_preserved = True
            kind = "NEW_DESTINATION"
        else:
            st.route_version += 1
            st.replan_count += 1
            if self._last_plan_t is not None:
                st.last_replan_interval = now - self._last_plan_t
            st.destination_preserved = True
            kind = "REPLAN"
        st.active = pts.copy()
        st.has_route = True
        self._last_plan_t = now
        # max lateral deviation of the active route from the original
        if len(st.original) >= 2:
            st.active_route_max_deviation = float(max(project(st.original, p)[1] for p in st.active[::4]))
        self.events.append((now, kind))
        self.events = self.events[-200:]
        return kind

    def on_navigation_status(self, status: str) -> None:
        self.st.navigation_status = status
        if status in ("SUCCEEDED",):
            pass

    def on_pose(self, x: float, y: float) -> None:
        st = self.st
        if not st.has_route or len(st.original) < 2:
            return
        p = np.array([x, y])
        s_o, d_o = project(st.original, p)
        st.deviation_from_original = d_o
        st.progress = float(np.clip(s_o / max(st.route_length, 1e-6), 0.0, 1.0))
        if len(st.active) >= 2:
            s_a, _ = project(st.active, p)
            st.distance_remaining = float(max(_cum(st.active)[-1] - s_a, 0.0))
        if st.destination is not None:
            st.destination_preserved = bool(
                len(st.active) and math.hypot(st.active[-1, 0] - st.destination[0],
                                              st.active[-1, 1] - st.destination[1]) <= self.cfg.same_destination_tol)
