"""Pedestrian-aware decision state machine (pure Python, deterministic, tick driven).

States (explicit transitions, see docs/PEDESTRIAN_AVOIDANCE.md for the full table)

  FOLLOW_GLOBAL_ROUTE       nothing relevant in the route corridor; normal speed
  OBSTACLE_DETECTED         a relevant obstacle was just established (one tick, records the situation)
  APPROACH_AND_REDUCE_SPEED reduced speed, speed profile to the stand-off point
  YIELD_AND_STOP            give priority: hold stopped (moving / uncertain / group / erratic / too close)
  ASSESS_BYPASS             stopped or approaching: 10-point checklist + local candidates
  BYPASS_LEFT / BYPASS_RIGHT validated bypass, Nav2 constrained by a keep-out mask, live revalidation
  PASSING_OBSTACLE          alongside the obstacle; any violation cancels and stops
  REJOIN_GLOBAL_ROUTE       return trajectory validated, rejoining the original route
  WAIT_FOR_CLEAR_PATH       bypass not permitted / not safe: hold stopped and keep re-assessing
  PROTECTIVE_STOP           supervisor PROTECTIVE_STOP or SENSOR_FAULT, or behaviour inputs unhealthy
  EMERGENCY_STOP            supervisor EMERGENCY_STOP (latched in the supervisor)
  GOAL_REACHED              Nav2 reports the goal reached

The machine can only output a speed CAP (<= the configured 0.5 m/s simulation cap) and keep-out
shapes for Nav2; it never commands motion. The default under uncertainty is STOP_AND_WAIT.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .geometry import cumulative_s, point_at, project, project_many
from .local_planner import KEEP, LEFT, RIGHT, SLOW, STOP, Candidate, Context, LocalPlanner, ObstacleView

FOLLOW = "FOLLOW_GLOBAL_ROUTE"
DETECTED = "OBSTACLE_DETECTED"
APPROACH = "APPROACH_AND_REDUCE_SPEED"
YIELD = "YIELD_AND_STOP"
ASSESS = "ASSESS_BYPASS"
BYP_L = "BYPASS_LEFT"
BYP_R = "BYPASS_RIGHT"
PASSING = "PASSING_OBSTACLE"
REJOIN = "REJOIN_GLOBAL_ROUTE"
WAIT = "WAIT_FOR_CLEAR_PATH"
PSTOP = "PROTECTIVE_STOP"
ESTOP = "EMERGENCY_STOP"
GOAL = "GOAL_REACHED"
ALL_STATES = [FOLLOW, DETECTED, APPROACH, YIELD, ASSESS, BYP_L, BYP_R, PASSING, REJOIN, WAIT, PSTOP, ESTOP, GOAL]
BYPASS_STATES = (BYP_L, BYP_R, PASSING, REJOIN)

CHECKLIST_NAMES = [
    "Sufficient verified road width",
    "Completely clear alternative corridor",
    "Full footprint passes with the pedestrian buffer",
    "Predicted occupancy outside the whole trajectory",
    "Alternative area is verified drivable",
    "Sufficient visibility ahead",
    "No oncoming vehicle or other moving obstacle",
    "No intersection, crossing, entrance, blind corner or crowd",
    "Safe return to the original route",
    "Sensors functioning and sufficiently confident",
]


@dataclass
class DecisionConfig:
    max_speed: float = 0.5                  # established simulation cap (never raised here)
    approach_speed: float = 0.30
    bypass_speed: float = 0.30
    comfort_decel: float = 0.25             # m/s^2 for the stop profile
    corridor_margin_person: float = 1.3     # corridor half width = footprint hw + this + 2 sigma (persons); must
                                            # exceed the 1.0 m human clearance (+ margin for estimation error)
    corridor_margin_object: float = 0.4
    corridor_sigma_cap: float = 0.6         # max widening of the person corridor by position uncertainty [m]
    detection_range: float = 14.0           # route distance ahead considered [m]
    prediction_window: float = 6.0          # s of prediction checked against the corridor
    assess_distance: float = 10.0           # start assessing a bypass within this distance [m]
    min_stationary_time: float = 5.0        # person must be stationary this long before a bypass [s]
    min_stationary_time_object: float = 2.0
    min_tracking_confidence: float = 0.6
    min_class_confidence: float = 0.5
    max_position_std: float = 0.35          # occupancy cannot be estimated conservatively above this [m]
    group_radius: float = 3.0               # persons within this distance form a group [m]
    crowd_count: int = 3
    crowd_radius: float = 10.0
    oncoming_speed: float = 0.3             # moving obstacles faster than this block the alternative corridor
    clear_time: float = 2.0                 # path must stay clear this long before resuming [s]
    assess_confirm_ticks: int = 5           # consecutive identical bypass decisions before executing
    plan_validation_timeout: float = 10.0   # Nav2 must produce a validated plan within this [s]
    rejoin_tolerance: float = 0.5           # lateral distance to the original route [m]
    rejoin_heading_tolerance: float = 0.3   # [rad]
    stopped_speed: float = 0.05
    replan_deviation: float = 1.0           # resume: active plan deviating more than this triggers a replan [m]
    nav_object_clearance: float = 0.4       # Nav2 plan vs static non-person obstacles (global replan check) [m]
    nav_object_clearance_continue: float = 0.3  # hysteresis: keep an already validated pass going down to this [m]
    rejoin_fallback_distance: float = 12.0  # rejoin accepted on a validated plan after this distance [m]
    mask_margin: float = 0.6                # keep-out disc = body + human clearance + this [m] (Nav2 headroom)


@dataclass
class Inputs:
    now: float
    ego: tuple[float, float, float]
    speed: float
    supervisor_state: str
    has_route: bool
    navigation_status: str                  # IDLE | ACTIVE | SUCCEEDED | ABORTED | CANCELED
    original_route: np.ndarray
    active_route: np.ndarray
    destination_id: int
    distance_to_goal: float
    obstacles: list[ObstacleView]
    lidar_ok: bool = True
    camera_ok: bool = True
    localization_ok: bool = True
    calibration_valid: bool = True
    tracks_fresh: bool = True
    lidar_xy: Optional[tuple[float, float]] = None


@dataclass
class ChecklistItem:
    number: int
    name: str
    passed: bool
    detail: str = ""


@dataclass
class Output:
    state: str
    previous_state: str
    time_in_state: float
    decision: str
    speed_cap: float
    hold: bool
    bypass_side: str
    primary: Optional[ObstacleView]
    obstacle_in_route: bool
    explanation: str
    reasons: list[str]
    left_status: str
    right_status: str
    checklist: list[ChecklistItem]
    rejoin_status: str
    candidates: list[Candidate]
    selected: Optional[str]
    nav2_plan_valid: bool
    nav2_violations: list[str]
    keepout_discs: list[tuple[float, float, float]]      # (x, y, radius)
    keepout_polygons: list[np.ndarray]
    request_replan: bool
    counters: dict[str, int]


@dataclass
class _Relevant:
    ob: ObstacleView
    s_route: float           # arc length of the obstacle's nearest body point on the route window
    d_bumper: float          # distance along the route from the bumper to the obstacle body
    in_corridor_now: bool
    predicted_entry: bool


class PedestrianBehavior:
    def __init__(self, planner: LocalPlanner, cfg: DecisionConfig | None = None) -> None:
        self.planner = planner
        self.cfg = cfg or DecisionConfig()
        self.state = FOLLOW
        self.prev = FOLLOW
        self.since = 0.0
        self.destination_id = -1
        self.primary_id: Optional[int] = None
        self.bypass_side = "NONE"
        self.bypass_ob: Optional[ObstacleView] = None
        self.bypass_started = 0.0
        self.plan_validated_once = False
        self.clear_since: Optional[float] = None
        self.confirm: list[str] = []
        self.history: list[str] = []          # explanation chain for the operator
        self.last_check: list[ChecklistItem] = []
        self.left_status = "NOT_EVALUATED"
        self.right_status = "NOT_EVALUATED"
        self.rejoin_status = "NOT_APPLICABLE"
        self.counters = {"bypasses_started": 0, "bypasses_completed": 0, "bypasses_aborted": 0,
                         "bypasses_rejected": 0}
        self.events: list[tuple[float, str, str, str]] = []
        self.replan_requested_at: Optional[float] = None
        self.rejoin_start_s: Optional[float] = None

    # ------------------------------------------------------------------ helpers
    def _go(self, new: str, now: float, why: str) -> None:
        if new == FOLLOW:
            self._last_reject_key = None
            self._static_validated_id = None
        if new != self.state:
            self.events.append((now, self.state, new, why))
            self.events = self.events[-300:]
            self.prev, self.state, self.since = self.state, new, now

    def _note(self, text: str) -> None:
        if text not in self.history[-3:]:
            self.history.append(text)
            self.history = self.history[-5:]

    def _assess(self, inp: Inputs, rel: _Relevant, cands: list[Candidate], cmap: dict[str, Candidate],
                ctx: Context, win: np.ndarray) -> tuple[Optional[Candidate], list[str]]:
        """Best valid bypass candidate and the failed checklist items (empty when every check passed)."""
        valid = [c for c in cands if c.name in (LEFT, RIGHT) and c.valid]
        best = min(valid, key=lambda c: c.cost) if valid else None
        items = self.checklist(inp, rel, cmap, best.name if best else None, ctx, win)
        self.last_check = items
        self.left_status = self._side_status(cmap.get(LEFT))
        self.right_status = self._side_status(cmap.get(RIGHT))
        failed = [f"CHECK_{i.number}_FAILED({i.name}: {i.detail})" for i in items if not i.passed]
        return best, failed

    def _reference(self, inp: Inputs) -> np.ndarray:
        if len(inp.original_route) >= 2:
            return inp.original_route
        return inp.active_route

    def _cap_to_stop(self, d_bumper: float, standoff: float, vmax: float) -> float:
        d = d_bumper - standoff
        if d <= 0.0:
            return 0.0
        return float(min(vmax, math.sqrt(2.0 * self.cfg.comfort_decel * d)))

    def _relevant(self, inp: Inputs, route: np.ndarray) -> list[_Relevant]:
        """Closest-in-path logic: obstacles in, or predicted to enter, the route corridor ahead."""
        cfg = self.cfg
        fp = self.planner.cfg.footprint
        if len(route) < 2:
            return []
        s_ego, _, _ = project(route, np.array(inp.ego[:2]))
        s_bumper = s_ego + fp.front
        total = float(cumulative_s(route)[-1])
        out: list[_Relevant] = []
        for ob in inp.obstacles:
            # uncertainty term capped: a camera-only track's (mostly range) uncertainty must not widen the
            # corridor over the whole road and verge
            hw = fp.hw + (cfg.corridor_margin_person + min(2.0 * ob.position_std, cfg.corridor_sigma_cap)
                          if ob.person_like else cfg.corridor_margin_object)
            sl = project_many(route, ob.body_points())
            ahead = (sl[:, 0] > s_bumper - 0.3) & (sl[:, 0] < min(s_bumper + cfg.detection_range, total + 0.5))
            inside = ahead & (np.abs(sl[:, 1]) <= hw)
            now_in = bool(np.any(inside))
            pred = False
            if not now_in and len(ob.pred_pos) and ob.speed > 0.15:
                n = int(cfg.prediction_window / max(ob.pred_dt, 1e-3)) + 1
                ps = project_many(route, ob.pred_pos[:n])
                rr = ob.pred_r[:n]
                pa = (ps[:, 0] > s_bumper - 0.3) & (ps[:, 0] < s_bumper + cfg.detection_range)
                pred = bool(np.any(pa & (np.abs(ps[:, 1]) - rr <= hw)))
            if now_in or pred:
                s_near = float(sl[inside, 0].min()) if now_in else float(np.min(sl[:, 0]))
                out.append(_Relevant(ob, s_near, max(s_near - s_bumper, 0.0), now_in, pred))
        out.sort(key=lambda r: r.d_bumper)
        return out

    def _road_persons(self, inp: Inputs) -> list[ObstacleView]:
        """Person-like tracks that count for group/crowd rules: camera-confirmed persons anywhere, or
        unclassified person-possible objects on the road / kerb buffer (not mis-localised roadside returns)."""
        grid = self.planner.grid
        out = []
        for o in inp.obstacles:
            if not o.person_like:
                continue
            if o.cls == "PERSON" or grid is None:
                out.append(o)
                continue
            from .drivable import BUFFER, ROAD
            if int(grid.classify(o.pos[None, :])[0]) in (ROAD, BUFFER):
                out.append(o)
        return out

    def _sensor_reasons(self, inp: Inputs) -> list[str]:
        r = []
        if not inp.lidar_ok:
            r.append("LIDAR_UNHEALTHY")
        if not inp.camera_ok:
            r.append("CAMERA_PERCEPTION_UNAVAILABLE")
        if not inp.localization_ok:
            r.append("LOCALIZATION_UNAVAILABLE")
        if not inp.calibration_valid:
            r.append("CAMERA_CALIBRATION_NOT_VALID")
        if not inp.tracks_fresh:
            r.append("TRACKER_OUTPUT_STALE")
        if inp.supervisor_state != "AUTONOMOUS_SIM":
            r.append(f"SUPERVISOR_{inp.supervisor_state}")
        return r

    # ------------------------------------------------------------------ policy
    def prohibitions(self, inp: Inputs, rel: _Relevant, others: list[ObstacleView]) -> list[str]:
        """Situations where a bypass must never be authorised (checked before any trajectory)."""
        cfg = self.cfg
        ob = rel.ob
        out = []
        persons = self._road_persons(inp)
        if ob.person_like:
            group = [o for o in persons if o.id != ob.id and float(np.hypot(*(o.pos - ob.pos))) <= cfg.group_radius]
            if group or "group" in ob.conflict_reason:
                out.append("GROUP_OF_PEDESTRIANS")
            if ob.motion == "ERRATIC":
                out.append("PEDESTRIAN_MOVING_UNPREDICTABLY")
            elif ob.motion != "STATIONARY":
                out.append(f"PEDESTRIAN_MOVING({ob.motion}, {ob.speed:.2f} m/s)")
            elif ob.stationary_time < cfg.min_stationary_time:
                out.append(f"PEDESTRIAN_STATIONARY_ONLY_{ob.stationary_time:.1f}s(<{cfg.min_stationary_time:.0f}s)")
            if ob.cls != "PERSON" or not ob.camera_confirmed:
                out.append("UNCLASSIFIED_OBJECT(person cannot be excluded)" if ob.cls != "PERSON"
                           else "PERSON_NOT_CAMERA_CONFIRMED")
            elif ob.class_confidence < cfg.min_class_confidence:
                out.append(f"LOW_CLASS_CONFIDENCE({ob.class_confidence:.2f})")
        else:
            if ob.motion not in ("STATIONARY",):
                out.append(f"OBSTACLE_NOT_STATIONARY({ob.motion})")
            elif ob.stationary_time < cfg.min_stationary_time_object:
                out.append("OBSTACLE_STATIONARY_TOO_SHORT")
        if ob.conflict:
            out.append(f"CONFLICTING_PERCEPTION({ob.conflict_reason})")
        if ob.tracking_confidence < cfg.min_tracking_confidence:
            out.append(f"UNCERTAIN_TRACK(confidence {ob.tracking_confidence:.2f})")
        if ob.person_like and (ob.position_std > cfg.max_position_std or len(ob.pred_pos) == 0):
            out.append("OCCUPANCY_CANNOT_BE_ESTIMATED")        # a static object's occupancy is its observed hull
        crowd = [o for o in persons if float(np.hypot(*(o.pos - ob.pos))) <= cfg.crowd_radius]
        if len(crowd) >= cfg.crowd_count:
            out.append(f"CROWD({len(crowd)} persons)")
        if not self.planner.geo.bypass_allowed:
            out.append(f"MAP_BOUNDARY_UNCERTAIN({self.planner.geo.status})")
        out += self._sensor_reasons(inp)
        return out

    def checklist(self, inp: Inputs, rel: _Relevant, cands: dict[str, Candidate], side: Optional[str],
                  ctx: Context, win: np.ndarray) -> list[ChecklistItem]:
        cfg = self.cfg
        pc = self.planner.cfg
        ob = rel.ob
        span = self.planner.obstacle_span(win, ob)
        free_l, free_r = self.planner.road_width_at(win, span)
        need = 2.0 * pc.footprint.hw + (pc.human_clearance if ob.person_like else pc.object_clearance)
        sel = cands.get(side) if side else None
        byp = [c for n, c in cands.items() if n in (LEFT, RIGHT)]
        items: list[ChecklistItem] = []

        def add(ok: bool, detail: str) -> None:
            items.append(ChecklistItem(len(items) + 1, CHECKLIST_NAMES[len(items)], bool(ok), detail))

        add(max(free_l, free_r) >= need,
            f"free road left {free_l:.1f} m / right {free_r:.1f} m, needed {need:.1f} m")
        clear = [c for c in byp if not any(r.startswith(("INTERSECTS", "OBSTACLE_CLEARANCE", "PERSON_CLEARANCE"))
                                           for r in c.reasons) and len(c.path)]
        add(bool(clear), "clear corridor on " + (",".join(c.name for c in clear) if clear else "neither side"))
        if sel is not None:
            add(sel.min_person_clearance >= pc.human_clearance and sel.min_obstacle_clearance >= pc.object_clearance,
                f"min person clearance {sel.min_person_clearance:.2f} m (>= {pc.human_clearance:.1f}), "
                f"obstacle {sel.min_obstacle_clearance:.2f} m")
            add(not any(r.startswith("ENTERS_PREDICTED") for r in sel.reasons),
                "outside predicted occupancy" if sel.valid else "; ".join(r for r in sel.reasons if "PREDICTED" in r)
                or "outside predicted occupancy")
            add(not any(r.startswith(("ENTERS_FOOTPATH", "OUTSIDE_MAP", "MAP_BOUNDARY", "USES_OPPOSING"))
                        for r in sel.reasons) and self.planner.geo.bypass_allowed,
                f"geometry {self.planner.geo.status}" + ("" if sel.valid else
                                                         "; " + "; ".join(r for r in sel.reasons if r.startswith(
                                                             ("ENTERS_FOOTPATH", "OUTSIDE", "USES_OPPOSING")))))
            seg = sel.path[: max(sel.return_start, 2)]
            vis_ok, vis_why = (self.planner.visibility(inp.lidar_xy, seg, inp.obstacles, exclude=ob.id)
                               if inp.lidar_xy is not None else (False, "LiDAR pose unknown"))
            add(vis_ok, vis_why or "passing zone observed by the LiDAR")
        else:
            add(False, "no bypass candidate selected")
            add(False, "no bypass candidate selected")
            add(False, "no bypass candidate selected")
            add(False, "no bypass candidate selected")
        movers = [o for o in inp.obstacles if o.id != ob.id and o.speed > cfg.oncoming_speed]
        blocking = []
        if sel is not None and movers:
            for o in movers:
                tmp = self.planner.evaluate(Candidate("tmp", sel.path, sel.speed, return_start=sel.return_start),
                                            [o], None, ctx, strict=False)
                if not tmp.valid or tmp.min_obstacle_clearance < 2.0 or tmp.min_person_clearance < 2.0:
                    blocking.append(f"#{o.id} {o.cls} {o.speed:.1f} m/s")
        add(not blocking, ("moving obstacle in the alternative corridor: " + ", ".join(blocking)) if blocking
            else "no moving obstacle conflicts with the corridor")
        zone_hits = [r for r in (sel.reasons if sel else []) if r.startswith("NO_BYPASS_ZONE")]
        persons = [o for o in self._road_persons(inp) if float(np.hypot(*(o.pos - ob.pos))) <= cfg.crowd_radius]
        crowd = len(persons) >= cfg.crowd_count
        if sel is None:
            zone_hits = sorted({r for c in byp for r in c.reasons if r.startswith("NO_BYPASS_ZONE")})
        add(not zone_hits and not crowd, "; ".join(zone_hits) if zone_hits else
            (f"crowd of {len(persons)}" if crowd else "no restricted zone on the path"))
        add(sel is not None and not any(r.startswith(("NO_SAFE_REJOIN", "CANNOT_REJOIN")) for r in sel.reasons),
            "return trajectory validated" if sel is not None and sel.valid else
            "; ".join(r for c in byp for r in c.reasons if "REJOIN" in r) or "no validated return trajectory")
        sens = self._sensor_reasons(inp)
        conf_ok = ob.tracking_confidence >= cfg.min_tracking_confidence and (
            not ob.person_like or ob.class_confidence >= cfg.min_class_confidence)
        add(not sens and conf_ok, ", ".join(sens) if sens else
            (f"tracking {ob.tracking_confidence:.2f}, class {ob.class_confidence:.2f}"))
        return items

    # ------------------------------------------------------------------ tick
    def step(self, inp: Inputs) -> Output:
        cfg = self.cfg
        now = inp.now
        reasons: list[str] = []
        cands: list[Candidate] = []
        selected: Optional[str] = None
        nav_ok, nav_viol = True, []
        discs: list[tuple[float, float, float]] = []
        polys: list[np.ndarray] = []
        request_replan = False
        hold = False
        decision = "CONTINUE"
        cap = cfg.max_speed

        if inp.destination_id != self.destination_id:
            self.destination_id = inp.destination_id
            self._abort_bypass(now, "new destination", count=False)
            self.history = []
            if self.state == GOAL:
                self._go(FOLLOW, now, "NEW_DESTINATION")

        route = self._reference(inp)
        ctx = Context(inp.ego, route, sensors_ok=not self._sensor_reasons(inp),
                      sensor_reasons=self._sensor_reasons(inp), lidar_xy=inp.lidar_xy)

        # ---- 1) supervisor states always dominate
        if inp.supervisor_state == "EMERGENCY_STOP":
            self._abort_bypass(now, "EMERGENCY_STOP")
            self._go(ESTOP, now, "SUPERVISOR_EMERGENCY_STOP")
            self._note("Emergency stop latched by the safety supervisor")
            return self._out(now, "PROTECTIVE_STOP", 0.0, True, ["SUPERVISOR_EMERGENCY_STOP"], cands, None,
                             True, [], [], [], False)
        if inp.supervisor_state in ("PROTECTIVE_STOP", "SENSOR_FAULT"):
            self._abort_bypass(now, inp.supervisor_state)
            self._go(PSTOP, now, f"SUPERVISOR_{inp.supervisor_state}")
            self._note(f"Safety supervisor {inp.supervisor_state.replace('_', ' ').lower()}")
            return self._out(now, "PROTECTIVE_STOP", 0.0, True, [f"SUPERVISOR_{inp.supervisor_state}"], cands,
                             None, True, [], [], [], False)
        if self.state in (ESTOP, PSTOP):
            self._go(FOLLOW, now, "SUPERVISOR_CLEARED")
        if not inp.lidar_ok or not inp.localization_ok or not inp.tracks_fresh:
            self._abort_bypass(now, "behaviour inputs unhealthy")
            self._go(PSTOP, now, "BEHAVIOUR_INPUTS_UNHEALTHY")
            rs = self._sensor_reasons(inp)
            self._note("Perception inputs unhealthy -> cart held")
            return self._out(now, "PROTECTIVE_STOP", 0.0, True, rs, cands, None, True, [], [], [], False)

        if inp.navigation_status == "SUCCEEDED":
            self._abort_bypass(now, "goal reached", count=False)
            self._go(GOAL, now, "NAV2_GOAL_SUCCEEDED")
            return self._out(now, "CONTINUE", cfg.max_speed, False, ["GOAL_REACHED"], cands, None, True, [], [],
                             [], False)
        if self.state == GOAL:
            return self._out(now, "CONTINUE", cfg.max_speed, False, ["GOAL_REACHED"], cands, None, True, [], [],
                             [], False)
        if not inp.has_route or len(route) < 2:
            if self.state != FOLLOW:
                self._go(FOLLOW, now, "NO_ACTIVE_ROUTE")
            return self._out(now, "CONTINUE", cfg.max_speed, False, ["NO_ACTIVE_ROUTE"], cands, None, True, [], [],
                             [], False)

        rel_all = self._relevant(inp, route)
        rel = rel_all[0] if rel_all else None
        win, s0, l0 = self.planner.local_route(ctx)
        pc = self.planner.cfg

        # ---- 2) active bypass: continuous revalidation
        if self.state in BYPASS_STATES:
            return self._bypass_tick(inp, ctx, route, rel_all, win)

        # ---- 3) nothing relevant in the corridor
        if rel is None:
            if self.state in (FOLLOW,):
                request_replan = self._resume_check(inp)
                return self._out(now, "CONTINUE", cfg.max_speed, False, [], cands, None, True, [], [], [],
                                 request_replan)
            # obstacle gone: must stay clear for clear_time before resuming
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= cfg.clear_time or self.state in (DETECTED, APPROACH, ASSESS) and inp.speed > 0.1:
                self._note("Path clear -> resuming the original route")
                self._go(FOLLOW, now, "PATH_CLEAR")
                self.primary_id = None
                self.clear_since = None
                request_replan = self._resume_check(inp)
                return self._out(now, "CONTINUE", cfg.max_speed, False, ["PATH_CLEAR"], cands, None, True, [], [],
                                 [], request_replan)
            return self._out(now, "STOP_AND_WAIT", 0.0, True,
                             [f"CLEARING({now - self.clear_since:.1f}/{cfg.clear_time:.0f}s)"], cands, None, True,
                             [], [], [], False)
        self.clear_since = None
        ob = rel.ob
        label = self._label(ob)
        standoff = pc.standoff_person if ob.person_like else pc.standoff_object

        if self.state == FOLLOW or self.primary_id is None:
            self.primary_id = ob.id
            self._go(DETECTED, now, f"{label} #{ob.id} in route at {rel.d_bumper:.1f} m")
            self.history = []
            self._note(f"{label} detected in route")
        elif ob.id != self.primary_id:
            self.primary_id = ob.id
            self._note(f"{label} #{ob.id} now closest in path")

        others = [o for o in inp.obstacles if o.id != ob.id]
        prohib = self.prohibitions(inp, rel, others)
        # Yield (hold) immediately for a moving / unpredictable person, a group or conflicting perception.
        # A young or uncertain but stationary track is approached at reduced speed up to the stand-off point.
        must_yield = ob.person_like and (ob.motion in ("MOVING_TOWARDS", "MOVING_AWAY", "CROSSING", "ERRATIC")
                                         or "GROUP_OF_PEDESTRIANS" in prohib or ob.conflict)
        stop_cap = self._cap_to_stop(rel.d_bumper, standoff, cfg.approach_speed)
        stopped = abs(inp.speed) < cfg.stopped_speed

        # candidates are evaluated every tick for the operator display (cheap: numpy)
        cands = self.planner.plan(inp.obstacles, ctx, ob)
        cmap = {c.name: c for c in cands}

        # ---- confirmed static non-person obstacle: the route is unavailable -> GLOBAL replanning by Nav2,
        #      accepted only when Nav2's new plan passes the same swept-footprint constraints.
        static_ok = (not ob.person_like and ob.motion == "STATIONARY" and not ob.conflict
                     and ob.tracking_confidence >= cfg.min_tracking_confidence and not self._sensor_reasons(inp))
        if static_ok and self.state in (DETECTED, APPROACH, ASSESS, YIELD, WAIT):
            # hysteresis memory: kept for this object until it is behind the cart (or another object becomes
            # primary); a failed tick still stops the cart, but resuming uses the continue threshold
            passing = getattr(self, "_static_validated_id", None) == ob.id
            clearance = cfg.nav_object_clearance_continue if passing else cfg.nav_object_clearance
            nav = self.planner.validate_path(inp.active_route, cfg.approach_speed, inp.obstacles, ctx,
                                             object_clearance=clearance)
            nav_ok, nav_viol = nav.valid, list(nav.reasons)
            if nav_ok:
                self._static_validated_id = ob.id
            if nav_ok:
                if self.state != APPROACH:
                    self._go(APPROACH, now, "GLOBAL_REPLAN_VALIDATED")
                self._note(f"Route replanned around the {label.lower()} (clearance "
                           f"{min(nav.min_obstacle_clearance, 99):.1f} m) -> continuing at reduced speed")
                return self._out(now, "CONTINUE_REDUCED", cfg.approach_speed, False,
                                 ["GLOBAL_REPLAN_AROUND_STATIC_OBSTACLE_VALIDATED"], cands, KEEP, True, [], [], [],
                                 False, primary=ob, in_route=True)
            cap = self._cap_to_stop(rel.d_bumper, standoff, cfg.approach_speed)
            if abs(inp.speed) < cfg.stopped_speed and cap == 0.0 and self.state != WAIT:
                self._go(WAIT, now, "WAITING_FOR_VALID_GLOBAL_REPLAN")
            elif self.state == DETECTED:
                self._go(APPROACH, now, "REDUCE_SPEED")
            self._note(f"{label} blocks the route -> waiting for a validated replan")
            return self._out(now, "STOP_AND_WAIT" if cap == 0.0 else "CONTINUE_REDUCED", cap, cap == 0.0,
                             ["WAITING_FOR_VALID_GLOBAL_REPLAN"] + nav_viol[:3], cands, None, False, nav_viol, [],
                             [], False, primary=ob, in_route=True)

        if self.state == DETECTED:
            if must_yield or rel.d_bumper <= standoff + 0.5:
                self._go(YIELD, now, "YIELD_" + ("MOVING_OR_UNCERTAIN" if must_yield else "CLOSE"))
                self._note("Giving way: " + self._why_yield(ob, prohib) + " -> stopping")
            else:
                self._go(APPROACH, now, "REDUCE_SPEED")
                self._note("Reducing speed")

        if self.state == APPROACH:
            cap = stop_cap
            decision = "CONTINUE_REDUCED"
            if must_yield:
                self._go(YIELD, now, "YIELD_MOVING_OR_UNCERTAIN")
                self._note("Giving way: " + self._why_yield(ob, prohib) + " -> stopping")
            elif rel.d_bumper <= cfg.assess_distance and not prohib:
                self._go(ASSESS, now, "ASSESS_WHILE_APPROACHING")
            elif rel.d_bumper <= standoff + 0.3 or stop_cap == 0.0:
                self._go(YIELD, now, "REACHED_STANDOFF")
                self._note("Cart stopped at the stand-off point")

        if self.state == YIELD:
            cap, hold, decision = 0.0, True, "STOP_AND_WAIT"
            if stopped:
                if prohib:
                    self._reject(now, prohib, cmap)
                    self._go(WAIT, now, "BYPASS_NOT_PERMITTED")
                else:
                    self._go(ASSESS, now, "ASSESS_WHILE_STOPPED")

        if self.state == WAIT and not must_yield and rel.d_bumper > standoff + 1.0:
            # stopped well before the stand-off point behind a stationary object: creep closer (stop profile)
            self._go(APPROACH, now, "CLOSE_UP_TO_STANDOFF")
            cap, hold, decision = stop_cap, stop_cap == 0.0, "CONTINUE_REDUCED"
            if rel.d_bumper <= cfg.assess_distance and not prohib:
                self._go(ASSESS, now, "ASSESS_WHILE_APPROACHING")

        if self.state == WAIT:
            cap, hold, decision = 0.0, True, "STOP_AND_WAIT"
            if prohib:
                self._reject(now, prohib, cmap, quiet=True)
                reasons += prohib
            else:
                best, failed = self._assess(inp, rel, cands, cmap, ctx, win)
                if best is not None and not failed:
                    self._go(ASSESS, now, "BYPASS_BECAME_FEASIBLE")
                else:
                    why = failed or ["NO_VALID_BYPASS"]
                    self._reject(now, why, cmap, quiet=True)
                    reasons += why

        if self.state == ASSESS:
            # stop profile while assessing (never closer than the stand-off point)
            cap = stop_cap if not stopped or rel.d_bumper > standoff + 0.3 else 0.0
            hold = cap == 0.0
            decision = "STOP_AND_WAIT" if hold else "CONTINUE_REDUCED"
            if prohib:
                self._reject(now, prohib, cmap)
                self._go(WAIT if stopped or stop_cap == 0.0 else YIELD, now, "BYPASS_NOT_PERMITTED")
                cap, hold, decision = 0.0, True, "STOP_AND_WAIT"
                self.confirm = []
            else:
                best, failed = self._assess(inp, rel, cands, cmap, ctx, win)
                if best is not None and not failed:
                    self.confirm.append(best.name)
                    self.confirm = self.confirm[-cfg.assess_confirm_ticks:]
                    selected = best.name
                    if len(self.confirm) >= cfg.assess_confirm_ticks and len(set(self.confirm)) == 1:
                        self._start_bypass(now, best, ob)
                        return self._bypass_tick(inp, ctx, route, rel_all, win)
                    reasons.append(f"CONFIRMING_{best.name}({len(self.confirm)}/{cfg.assess_confirm_ticks})")
                else:
                    self.confirm = []
                    why = failed or ["NO_VALID_BYPASS"]
                    self._reject(now, why, cmap)
                    if stopped or stop_cap == 0.0:
                        self._go(WAIT, now, "NO_SAFE_BYPASS")
                        cap, hold = 0.0, True
                    decision = "STOP_AND_WAIT"
                    reasons += why

        if self.state in (YIELD, WAIT) and not prohib and not rel.in_corridor_now and rel.predicted_entry:
            reasons.append("WAITING_FOR_PREDICTED_CROSSING")
        reasons = prohib + [r for r in reasons if r not in prohib]
        return self._out(now, decision, cap, hold, reasons, cands, selected, True, [], discs, polys, request_replan,
                         primary=ob, in_route=True)

    # ------------------------------------------------------------------ bypass execution
    def _start_bypass(self, now: float, cand: Candidate, ob: ObstacleView) -> None:
        self.bypass_side = "LEFT" if cand.name == LEFT else "RIGHT"
        self.bypass_ob = ob
        self.bypass_started = now
        self.plan_validated_once = False
        self.counters["bypasses_started"] += 1
        self.rejoin_status = "PENDING"
        self.rejoin_start_s = None
        self.confirm = []
        self._go(BYP_L if cand.name == LEFT else BYP_R, now, "BYPASS_VALIDATED")
        self._note(f"{self.bypass_side.title()} bypass validated (clearance {cand.min_person_clearance:.1f} m)")

    def _abort_bypass(self, now: float, why: str, count: bool = True) -> None:
        if self.state in BYPASS_STATES:
            if count:
                self.counters["bypasses_aborted"] += 1
                self._note(f"Bypass cancelled: {why}")
            self.events.append((now, self.state, "ABORT", why))
        self.bypass_side = "NONE"
        self.bypass_ob = None
        self.rejoin_status = "NOT_APPLICABLE"

    def _mask_for(self, ob: ObstacleView, route: np.ndarray) -> tuple[list, list]:
        """Keep-out shapes that steer Nav2's planner onto the validated side."""
        pc = self.planner.cfg
        clearance = pc.human_clearance if ob.person_like else pc.object_clearance
        r = max(ob.radius, 0.25) + clearance + self.cfg.mask_margin
        discs = [(float(ob.pos[0]), float(ob.pos[1]), float(r))]
        s, lat, _ = project(route, ob.pos)
        p, h = point_at(route, s)
        n = np.array([-math.sin(h), math.cos(h)])
        t = np.array([math.cos(h), math.sin(h)])
        side = 1.0 if self.bypass_side == "RIGHT" else -1.0   # block the side NOT chosen
        a, b = lat, lat + side * 8.0
        L = r + 1.0
        poly = np.array([p + t * -L + n * a, p + t * L + n * a, p + t * L + n * b, p + t * -L + n * b])
        return discs, [poly]

    def _bypass_tick(self, inp: Inputs, ctx: Context, route: np.ndarray, rel_all: list[_Relevant], win: np.ndarray,
                     just_started: bool = False) -> Output:
        cfg = self.cfg
        pc = self.planner.cfg
        now = inp.now
        ob_old = self.bypass_ob
        # re-identify the bypassed obstacle (track id may persist; else nearest)
        ob = None
        for o in inp.obstacles:
            if ob_old is not None and o.id == ob_old.id:
                ob = o
        if ob is None and ob_old is not None:
            near = [o for o in inp.obstacles if float(np.hypot(*(o.pos - ob_old.pos))) < 1.5]
            ob = near[0] if near else None
        fp = pc.footprint
        s_ego, lat_ego, _ = project(route, np.array(inp.ego[:2]))
        reasons: list[str] = []
        discs, polys = ([], [])
        ref_ob = ob if ob is not None else ob_old
        if ref_ob is not None:
            discs, polys = self._mask_for(ref_ob, route)
        # live revalidation of everything that can invalidate the manoeuvre
        abort: list[str] = []
        if ob is not None:
            if ob.person_like and ob.motion not in ("STATIONARY",):
                abort.append(f"PEDESTRIAN_STARTED_MOVING({ob.motion})")
            if ob.conflict:
                abort.append("CONFLICTING_PERCEPTION")
        sens = self._sensor_reasons(inp)
        if sens:
            abort += sens
        # validate Nav2's active plan with the same hard constraints
        nav = self.planner.validate_path(inp.active_route, cfg.bypass_speed, inp.obstacles, ctx)
        nav_ok, nav_viol = nav.valid, list(nav.reasons)
        # the plan must pass on the selected side of the obstacle
        side_ok = True
        if ref_ob is not None and len(nav.path) >= 2:
            sl = project_many(route, nav.path)
            s_ob, lat_ob, _ = project(route, ref_ob.pos)
            near = np.abs(sl[:, 0] - s_ob) < 1.0
            if np.any(near):
                lat_plan = float(np.mean(sl[near, 1]))
                side_ok = (lat_plan > lat_ob) if self.bypass_side == "LEFT" else (lat_plan < lat_ob)
        if not side_ok:
            nav_ok = False
            nav_viol.append(f"NAV2_PLAN_ON_WRONG_SIDE(expected {self.bypass_side})")
        if nav_ok:
            self.plan_validated_once = True
        # other obstacles appearing in the bypass path (new movers, other persons)
        for r in rel_all:
            o = r.ob
            if ref_ob is not None and o.id == ref_ob.id:
                continue
            if o.speed > cfg.oncoming_speed or o.person_like:
                tmp = self.planner.evaluate(Candidate("tmp", nav.path, cfg.bypass_speed), [o], None, ctx, strict=False)
                if not tmp.valid:
                    abort.append(f"NEW_OBSTACLE_IN_BYPASS_PATH(#{o.id} {o.cls})")
        cap, hold, decision = cfg.bypass_speed, False, "BYPASS_" + self.bypass_side
        if not nav_ok:
            if self.plan_validated_once and any(v.startswith(("INTERSECTS", "PERSON_CLEARANCE", "ENTERS_PREDICTED",
                                                              "INTERSECTS_OBSTACLE")) for v in nav_viol):
                abort.append("BYPASS_PATH_INVALIDATED(" + "; ".join(nav_viol[:2]) + ")")
            elif now - self.bypass_started > cfg.plan_validation_timeout:
                abort.append("NAV2_PLAN_NOT_VALIDATED_IN_TIME(" + "; ".join(nav_viol[:2]) + ")")
            else:
                cap, hold = 0.0, True
                reasons.append("WAITING_FOR_VALIDATED_NAV2_PLAN")
        if abort:
            self._abort_bypass(now, abort[0])
            self.counters["bypasses_rejected"] += 0
            self._go(YIELD, now, "BYPASS_CANCELLED")
            self._note("Cart stopped: " + self._human(abort[0]))
            self.primary_id = ob.id if ob is not None else None
            return self._out(now, "STOP_AND_WAIT", 0.0, True, ["BYPASS_CANCELLED"] + abort, [], None, nav_ok,
                             nav_viol, [], [], False, primary=ob, in_route=True)
        # progress along the manoeuvre
        if ref_ob is not None:
            span = self.planner.obstacle_span(route, ref_ob)
            front_s = s_ego + fp.front
            rear_s = s_ego - fp.rear
            if self.state in (BYP_L, BYP_R) and front_s >= span[0] - 0.5:
                self._go(PASSING, now, "ALONGSIDE_OBSTACLE")
                self._note("Passing the pedestrian" if ref_ob.person_like else "Passing the obstacle")
            if self.state == PASSING and rear_s >= span[1] + pc.human_clearance * 0.5:
                self._go(REJOIN, now, "OBSTACLE_BEHIND")
                self.rejoin_status = "IN_PROGRESS"
                self._note("Rejoining the original route")
        if self.state == REJOIN:
            # rejoin complete when back on the original route and aligned
            p, h = point_at(route, s_ego)
            dh = abs((inp.ego[2] - h + math.pi) % (2 * math.pi) - math.pi)
            if self.rejoin_start_s is None:
                self.rejoin_start_s = s_ego
            aligned = abs(lat_ego) <= cfg.rejoin_tolerance and dh <= cfg.rejoin_heading_tolerance
            fallback = (s_ego - self.rejoin_start_s > cfg.rejoin_fallback_distance and nav_ok
                        and abs(lat_ego) <= 2.0 * cfg.rejoin_tolerance)
            if aligned or fallback:
                self.counters["bypasses_completed"] += 1
                self.rejoin_status = "COMPLETE"
                self._note("Rejoined the original route -> continuing to the destination")
                self.bypass_side, self.bypass_ob, self.primary_id = "NONE", None, None
                self._go(FOLLOW, now, "REJOIN_COMPLETE")
                return self._out(now, "CONTINUE", cfg.max_speed, False, ["REJOIN_COMPLETE"], [], None, nav_ok,
                                 nav_viol, [], [], False)
        # candidate display during the manoeuvre (decision above does not depend on it): every 5th tick
        self._bypass_ticks = getattr(self, "_bypass_ticks", 0) + 1
        if ref_ob is not None and (self._bypass_ticks % 5 == 1 or not getattr(self, "_bypass_cands", None)):
            self._bypass_cands = self.planner.plan(inp.obstacles, ctx, ref_ob)
        cands = getattr(self, "_bypass_cands", []) if ref_ob is not None else []
        selected = LEFT if self.bypass_side == "LEFT" else RIGHT
        return self._out(now, decision, cap, hold, reasons, cands, selected, nav_ok, nav_viol, discs, polys, False,
                         primary=ob or ob_old, in_route=True)

    # ------------------------------------------------------------------ misc
    def _resume_check(self, inp: Inputs) -> bool:
        """After waiting, ask for a replan when Nav2's plan still detours around a vanished obstacle."""
        if len(inp.original_route) < 2 or len(inp.active_route) < 2:
            return False
        if self.replan_requested_at is not None and inp.now - self.replan_requested_at < 4.0:
            return False
        s_ego, _, _ = project(inp.active_route, np.array(inp.ego[:2]))
        cs = cumulative_s(inp.active_route)
        ahead = inp.active_route[(cs >= s_ego) & (cs <= s_ego + 20.0)]
        if len(ahead) == 0:
            return False
        dev = np.abs(project_many(inp.original_route, ahead)[:, 1])
        if float(dev.max()) > self.cfg.replan_deviation:
            self.replan_requested_at = inp.now
            return True
        return False

    def _side_status(self, c: Optional[Candidate]) -> str:
        if c is None:
            return "NOT_EVALUATED"
        if c.valid:
            return f"VALID(offset {c.offset:+.1f} m, clearance {min(c.min_person_clearance, 99):.1f} m)"
        return "REJECTED: " + "; ".join(c.reasons[:3])

    def _reject(self, now: float, why: list[str], cmap: dict[str, Candidate], quiet: bool = False) -> None:
        self.left_status = self._side_status(cmap.get(LEFT)) if LEFT in cmap else self.left_status
        self.right_status = self._side_status(cmap.get(RIGHT)) if RIGHT in cmap else self.right_status
        key = why[0].split("(")[0]
        if not quiet and key != getattr(self, "_last_reject_key", None):
            # count distinct rejection episodes, not every re-assessment of the same situation
            self.counters["bypasses_rejected"] += 1
            self._last_reject_key = key
        main = self._human(why[0])
        sides = []
        for side, st in (("Left", self.left_status), ("Right", self.right_status)):
            if st.startswith("REJECTED"):
                sides.append(f"{side} bypass rejected: {self._human(st.split(': ', 1)[1].split(';')[0])}")
        text = "Bypass not permitted: " + main
        if sides and not any(k in why[0] for k in ("GROUP", "MOVING", "UNCLASSIFIED", "CONFLICT", "STATIONARY_ONLY",
                                                     "LIDAR", "CAMERA", "SUPERVISOR", "MAP_BOUNDARY")):
            text = " -> ".join(sides)
        self._note(text)
        self._note("Waiting for the path to clear")

    def _label(self, ob: ObstacleView) -> str:
        if ob.cls == "PERSON":
            return "Pedestrian"
        if ob.cls == "VEHICLE":
            return "Vehicle"
        if ob.cls == "STATIC_OBSTACLE":
            return "Obstacle"
        return "Unclassified object" if ob.person_like else "Object"

    def _why_yield(self, ob: ObstacleView, prohib: list[str]) -> str:
        if any("GROUP" in p for p in prohib):
            return "group of pedestrians"
        if ob.motion == "ERRATIC":
            return "pedestrian moving unpredictably"
        if ob.motion not in ("STATIONARY",):
            return f"pedestrian {ob.motion.lower().replace('_', ' ')}"
        if ob.conflict:
            return "conflicting perception"
        return "uncertain track"

    @staticmethod
    def _human(code: str) -> str:
        table = {
            "GROUP_OF_PEDESTRIANS": "group of pedestrians (never pass between people)",
            "PEDESTRIAN_MOVING_UNPREDICTABLY": "pedestrian moving unpredictably",
            "UNCLASSIFIED_OBJECT": "object not classified (a person cannot be excluded)",
            "PERSON_NOT_CAMERA_CONFIRMED": "person not confirmed by a calibrated camera",
            "CONFLICTING_PERCEPTION": "conflicting perception",
            "UNCERTAIN_TRACK": "uncertain track",
            "OCCUPANCY_CANNOT_BE_ESTIMATED": "pedestrian's future occupancy cannot be estimated",
            "CROWD": "crowd",
            "MAP_BOUNDARY_UNCERTAIN": "road boundary not verified",
            "LIDAR_UNHEALTHY": "LiDAR unhealthy",
            "CAMERA_PERCEPTION_UNAVAILABLE": "camera perception unavailable",
            "CAMERA_CALIBRATION_NOT_VALID": "camera calibration not valid",
            "LOCALIZATION_UNAVAILABLE": "localisation unavailable",
            "PERSON_CLEARANCE": "insufficient clearance",
            "INTERSECTS_PERSON": "path through the pedestrian",
            "INTERSECTS_OBSTACLE": "path through an obstacle",
            "OBSTACLE_CLEARANCE": "insufficient obstacle clearance",
            "ENTERS_PREDICTED_OCCUPANCY": "enters the pedestrian's predicted space",
            "ENTERS_FOOTPATH_OR_KERB_BUFFER": "would enter the footpath/kerb",
            "ENTERS_FOOTPATH_GRASS_OR_RESTRICTED_AREA": "would leave the road (footpath/grass)",
            "OUTSIDE_MAP": "outside the map",
            "USES_OPPOSING_HALF_OUTSIDE_PERMITTED_PASSING_AREA": "opposing half of the road outside a passing area",
            "CURVATURE_LIMIT": "turn too tight for the cart",
            "NO_BYPASS_ZONE": "intersection/crossing zone",
            "NO_SAFE_REJOIN": "no safe return to the route",
            "CANNOT_REJOIN_WITHIN_ROUTE_WINDOW": "no room to return to the route",
            "SENSOR_STATE_INSUFFICIENT": "sensor state insufficient",
            "PEDESTRIAN_STARTED_MOVING": "pedestrian started moving",
            "NEW_OBSTACLE_IN_BYPASS_PATH": "new obstacle in the bypass path",
            "BYPASS_PATH_INVALIDATED": "bypass path no longer safe",
            "NAV2_PLAN_NOT_VALIDATED_IN_TIME": "no validated plan from Nav2",
            "NO_LATERAL_SPACE": "no lateral space",
            "NO_VALID_BYPASS": "no valid bypass",
        }
        key = code.split("(")[0]
        if key.startswith("CHECK_"):
            inner = code.split("(", 1)[1].rstrip(")") if "(" in code else code
            return inner.split(":")[0].lower() + (": " + inner.split(":", 1)[1].strip() if ":" in inner else "")
        if key.startswith("PEDESTRIAN_MOVING"):
            return "pedestrian moving"
        if key.startswith("PEDESTRIAN_STATIONARY_ONLY"):
            return "pedestrian not yet confirmed stationary"
        if key.startswith("SUPERVISOR_"):
            return "safety supervisor " + key[len("SUPERVISOR_"):].lower()
        if key.startswith("OBSTACLE_NOT_STATIONARY"):
            return "obstacle moving"
        return table.get(key, code.lower().replace("_", " "))

    def _out(self, now: float, decision: str, cap: float, hold: bool, reasons: list[str], cands: list[Candidate],
             selected: Optional[str], nav_ok: bool, nav_viol: list[str], discs: list, polys: list,
             request_replan: bool, primary: Optional[ObstacleView] = None, in_route: bool = False) -> Output:
        cap = float(min(max(cap, 0.0), self.cfg.max_speed))
        return Output(state=self.state, previous_state=self.prev, time_in_state=now - self.since, decision=decision,
                      speed_cap=cap, hold=hold or cap == 0.0, bypass_side=self.bypass_side, primary=primary,
                      obstacle_in_route=in_route, explanation=" -> ".join(self.history), reasons=reasons,
                      left_status=self.left_status, right_status=self.right_status, checklist=list(self.last_check),
                      rejoin_status=self.rejoin_status, candidates=cands, selected=selected, nav2_plan_valid=nav_ok,
                      nav2_violations=nav_viol, keepout_discs=discs, keepout_polygons=polys,
                      request_replan=request_replan, counters=dict(self.counters))


__all__ = ["PedestrianBehavior", "DecisionConfig", "Inputs", "Output", "ChecklistItem", "ALL_STATES", "KEEP", "SLOW",
           "STOP", "LEFT", "RIGHT"]
