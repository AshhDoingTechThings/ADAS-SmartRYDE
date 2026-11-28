"""Navigation goals: validate against the real map, then send through Nav2's NavigateToPose action."""
from __future__ import annotations

import logging
import math
import time

from ..config.interfaces import InterfaceConfig
from ..ros_executor import Gateway, TriggerOutcome
from ..schemas.commands import GoalValidation, NavGoalRequest, NavGoalResult
from ..state_store import StateStore
from .map_service import MapService

log = logging.getLogger("adas_dashboard.navigation")


class NavigationService:
    def __init__(self, cfg: InterfaceConfig, maps: MapService, gateway: Gateway, store: StateStore) -> None:
        self._cfg = cfg
        self._maps = maps
        self._gateway = gateway
        self._store = store
        self.frame = cfg.actions["navigate_to_pose"].frame

    def validate(self, req: NavGoalRequest) -> GoalValidation:
        def reject(reason: str, x: float | None = None, y: float | None = None) -> GoalValidation:
            return GoalValidation(valid=False, reason=reason, x=x, y=y, yaw=req.yaw, waypoint=req.waypoint,
                                  frame=self.frame)

        if req.waypoint is not None:
            if req.waypoint not in self._maps.waypoints:
                return reject(f"unknown waypoint {req.waypoint!r}; allowed: {sorted(self._maps.waypoints)}")
            x, y, yaw = self._maps.waypoints[req.waypoint]
        else:
            assert req.x is not None and req.y is not None      # guaranteed by NavGoalRequest validation
            x, y, yaw = req.x, req.y, req.yaw
        pose = self._store.fresh_value("tf_pose", self._cfg.tf.stale_after_s)
        if pose is not None and math.dist((x, y), (pose["x"], pose["y"])) > self._cfg.navigation.max_goal_distance_m:
            return reject(f"target is more than {self._cfg.navigation.max_goal_distance_m:.0f} m from the cart", x, y)
        ok, reason = self._maps.drivable(x, y, self._cfg.navigation.goal_clearance_radius_m)
        if not ok:
            return reject(reason, x, y)
        return GoalValidation(valid=True, reason=reason, x=round(x, 3), y=round(y, 3), yaw=round(yaw, 4),
                              waypoint=req.waypoint, frame=self.frame)

    async def send(self, req: NavGoalRequest) -> NavGoalResult:
        v = self.validate(req)
        if not v.valid:
            return NavGoalResult(accepted=False, goal_id=None, message=f"goal rejected: {v.reason}", validation=v)
        assert v.x is not None and v.y is not None and v.yaw is not None
        out = await self._gateway.send_goal(v.x, v.y, v.yaw, self.frame)
        label = v.waypoint or f"({v.x:.1f}, {v.y:.1f})"
        if out.accepted:
            self._store.update("dashboard_goal", {"goal_id": out.goal_id, "x": v.x, "y": v.y, "yaw": v.yaw,
                                                  "waypoint": v.waypoint, "sent_wall_time": time.time()})
            self._store.add_event("info", "navigation", f"dashboard goal {label} sent: {out.message}")
        else:
            self._store.add_event("warn", "navigation", f"dashboard goal {label} not sent: {out.message}")
        log.info("navigation goal", extra={"target": label, "accepted": out.accepted, "detail": out.message})
        return NavGoalResult(accepted=out.accepted, goal_id=out.goal_id, message=out.message, validation=v)

    async def cancel(self) -> TriggerOutcome:
        out = await self._gateway.cancel_goal()
        self._store.add_event("info" if out.success else "warn", "navigation", f"cancel goal: {out.message}")
        return out
