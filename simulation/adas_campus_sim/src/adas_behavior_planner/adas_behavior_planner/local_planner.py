"""Local trajectory planner: candidate generation, hard constraints, then cost ranking.

Candidates are built relative to the reference global route (the ORIGINAL route of the current
destination, see adas_campus_navigation/route_manager):

  KEEP_ROUTE     stay on the route at the normal speed
  SLOW_FOLLOW    stay on the route at the reduced approach speed
  STOP_AND_WAIT  stop at the stand-off point before the obstacle (always the fallback)
  BYPASS_LEFT    lateral offset to the left, hold while passing, smooth return (rejoin)
  BYPASS_RIGHT   same to the right

Every candidate is checked over its COMPLETE swept footprint (rectangle at every 0.25 m pose).
Hard constraints are evaluated first and ALL failures are recorded; the weighted cost is only used
to rank candidates that passed every hard constraint. A low cost can never make an invalid
candidate valid.

The selected candidate is not driven directly: the behaviour node turns it into restrictions for
Nav2 (keep-out mask + speed limit) and validates Nav2's actual plan with :meth:`validate_path`.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .drivable import BUFFER, KEEPOUT, OUTSIDE, ROAD, DrivableGrid, GeometryConfig
from .geometry import (Footprint, cumulative_s, curvature, disc_polygon, footprint_points, offset_path, path_length,
                       poses_of, project, project_many, rect_point_distance, resample)

KEEP, SLOW, STOP, LEFT, RIGHT = "KEEP_ROUTE", "SLOW_FOLLOW", "STOP_AND_WAIT", "BYPASS_LEFT", "BYPASS_RIGHT"


@dataclass
class PlannerConfig:
    footprint: Footprint = field(default_factory=Footprint)
    ds: float = 0.25                     # pose spacing for the swept-footprint check [m]
    human_clearance: float = 1.0         # swept footprint -> person body [m]
    object_clearance: float = 0.5        # swept footprint -> other obstacle [m]
    occupancy_margin: float = 0.15       # swept footprint -> predicted occupancy disc [m]
    road_edge_margin: float = 0.40       # bypass footprint must stay this far inside the verified road [m]
    min_turning_radius: float = 3.2      # Hybrid-A* minimum turning radius [m]
    curvature_tolerance: float = 0.05       # candidates (own two-arc geometry)
    nav_curvature_tolerance: float = 0.15   # Nav2's smoothed Hybrid-A* path (same tolerance as the regression check;
                                            # 1/3.2 m * 1.15 = 0.36 1/m, physical limit 1/2.86 m = 0.35 1/m)
    nearby_margin: float = 4.0              # obstacles farther than this from the route window are not evaluated
    max_lateral_accel: float = 0.6       # [m/s^2]
    max_speed: float = 0.5               # established simulation cap - never raised here
    approach_speed: float = 0.30
    bypass_speed: float = 0.30
    transition_length: float = 7.0       # longitudinal length of each lateral transition [m]
    min_transition_length: float = 3.0
    pass_margin_before: float = 1.0      # full offset reached this far before the obstacle [m]
    pass_margin_after: float = 2.5       # full offset held this far after the obstacle (rear overhang + buffer)
    rejoin_tail: float = 3.0             # route kept after the return to check the rejoin [m]
    offset_step: float = 0.2
    max_offset: float = 3.2
    standoff_person: float = 3.0         # stop this far before a person (bumper -> body) [m]
    standoff_object: float = 2.0
    lookahead: float = 25.0              # route length considered ahead of the vehicle [m]
    visibility_range: float = 11.5       # usable LiDAR range for the visibility check [m]
    wait_time_estimate: float = 30.0     # s, cost model only
    w_deviation: float = 1.0
    w_clearance: float = 2.0
    w_smoothness: float = 5.0
    w_curvature: float = 2.0
    w_time: float = 0.05
    w_dynamic: float = 3.0
    w_rejoin: float = 0.05


@dataclass
class ObstacleView:
    """The planner's view of a tracked obstacle (map frame)."""

    id: int
    cls: str
    person_like: bool
    pos: np.ndarray
    vel: np.ndarray
    radius: float
    hull: np.ndarray
    motion: str = "UNKNOWN"
    speed: float = 0.0
    stationary_time: float = 0.0
    position_std: float = 0.1
    tracking_confidence: float = 1.0
    class_confidence: float = 0.0
    camera_confirmed: bool = False
    conflict: bool = False
    conflict_reason: str = ""
    distance: float = math.inf
    pred_dt: float = 0.5
    pred_pos: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    pred_r: np.ndarray = field(default_factory=lambda: np.zeros(0))

    def body_points(self) -> np.ndarray:
        """Points used for clearance: person = disc (robust to partial LiDAR hulls), objects = hull + disc."""
        r = max(self.radius, 0.25 if self.person_like else 0.1)
        disc = disc_polygon(float(self.pos[0]), float(self.pos[1]), r, 16)
        if self.person_like or len(self.hull) == 0:
            return disc
        return np.vstack([self.hull, self.pos[None, :]])


@dataclass
class Candidate:
    name: str
    path: np.ndarray
    speed: float
    offset: float = 0.0
    valid: bool = True
    reasons: list[str] = field(default_factory=list)
    cost: float = math.inf
    terms: dict[str, float] = field(default_factory=dict)
    min_person_clearance: float = math.inf
    min_obstacle_clearance: float = math.inf
    max_curvature: float = 0.0
    return_start: int = 0             # index where the return transition begins
    stop_s: Optional[float] = None    # STOP_AND_WAIT: arc length of the stop point on the route


@dataclass
class Context:
    """Everything a planning cycle needs besides the obstacles."""

    ego: tuple[float, float, float]
    route: np.ndarray                 # reference route (resampled), map frame
    sensors_ok: bool = True
    sensor_reasons: list[str] = field(default_factory=list)
    lidar_xy: Optional[tuple[float, float]] = None


def _smooth(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return 0.5 - 0.5 * np.cos(math.pi * x)


def lateral_shift(x: np.ndarray, length: float, d: float) -> np.ndarray:
    """Two-arc (S-curve) lateral profile reaching ``d`` after ``length`` metres.

    Two tangent circular arcs of equal radius R = (L^2 + d^2) / (4 |d|) give the smallest peak curvature
    of any lateral shift of ``d`` over ``L`` - the same primitive a Dubins/Hybrid-A* planner uses.
    """
    x = np.clip(np.asarray(x, dtype=float), 0.0, length)
    ad = abs(d)
    if ad < 1e-9 or length <= 1e-9:
        return np.full_like(x, d if length <= 1e-9 else 0.0)
    R = (length ** 2 + ad ** 2) / (4.0 * ad)
    first = x <= length / 2.0
    y = np.empty_like(x)
    y[first] = R - np.sqrt(np.maximum(R ** 2 - x[first] ** 2, 0.0))
    xr = length - x[~first]
    y[~first] = ad - (R - np.sqrt(np.maximum(R ** 2 - xr ** 2, 0.0)))
    return np.sign(d) * y


class LocalPlanner:
    def __init__(self, cfg: PlannerConfig | None = None, grid: Optional[DrivableGrid] = None,
                 geometry: Optional[GeometryConfig] = None) -> None:
        self.cfg = cfg or PlannerConfig()
        self.grid = grid
        self.geo = geometry or GeometryConfig(status="MISSING")

    # ------------------------------------------------------------------ helpers
    def obstacle_span(self, route: np.ndarray, ob: ObstacleView) -> tuple[float, float, float, float]:
        """(s_min, s_max, lat_min, lat_max) of the obstacle body on the route."""
        sl = project_many(route, ob.body_points())
        return float(sl[:, 0].min()), float(sl[:, 0].max()), float(sl[:, 1].min()), float(sl[:, 1].max())

    def local_route(self, ctx: Context) -> tuple[np.ndarray, float, float]:
        """Route window ahead of the vehicle, resampled; returns (window, s0 on the route, lateral offset)."""
        ego_xy = np.array(ctx.ego[:2])
        s0, l0, _ = project(ctx.route, ego_xy)
        cs = cumulative_s(ctx.route)
        end = min(s0 + self.cfg.lookahead, cs[-1])
        keep = (cs >= s0 - 1e-6) & (cs <= end + 1e-6)
        pts = ctx.route[keep]
        from .geometry import point_at
        start, _ = point_at(ctx.route, s0)
        stop, _ = point_at(ctx.route, end)
        win = np.vstack([start[None, :], pts, stop[None, :]])
        return resample(win, self.cfg.ds), s0, l0

    def _times(self, path: np.ndarray, speed: float) -> np.ndarray:
        return cumulative_s(path) / max(speed, 0.05)

    # ------------------------------------------------------------------ constraint evaluation
    def evaluate(self, cand: Candidate, obstacles: list[ObstacleView], offsets: Optional[np.ndarray],
                 ctx: Context, strict: bool = True, bypass: bool = False,
                 object_clearance: Optional[float] = None, curvature_tolerance: Optional[float] = None) -> Candidate:
        cfg = self.cfg
        k_tol = cfg.curvature_tolerance if curvature_tolerance is None else curvature_tolerance
        obj_clear = cfg.object_clearance if object_clearance is None else object_clearance
        fp = cfg.footprint
        reasons: list[str] = []
        path = cand.path
        if len(path) < 2:
            cand.valid, cand.reasons = False, ["EMPTY_PATH"]
            return cand
        poses = poses_of(path)
        ret = cand.return_start if bypass else len(path)
        min_p, min_o = math.inf, math.inf
        dyn = 0.0
        for ob in obstacles:
            pts = ob.body_points()
            d_all = rect_point_distance(poses, pts, fp).min(axis=1)
            d = float(d_all.min())
            if ob.person_like:
                min_p = min(min_p, d)
                if d < cfg.human_clearance:
                    tag = "INTERSECTS_PERSON" if d <= 0.0 else "PERSON_CLEARANCE"
                    reasons.append(f"{tag}(#{ob.id} {d:.2f} m < {cfg.human_clearance:.2f} m)")
                    if bypass and np.any(d_all[ret:] < cfg.human_clearance):
                        reasons.append(f"NO_SAFE_REJOIN(return path within {cfg.human_clearance:.1f} m of #{ob.id})")
            else:
                min_o = min(min_o, d)
                if d < obj_clear:
                    tag = "INTERSECTS_OBSTACLE" if d <= 0.0 else "OBSTACLE_CLEARANCE"
                    reasons.append(f"{tag}(#{ob.id} {ob.cls} {d:.2f} m < {obj_clear:.2f} m)")
            # predicted occupancy: the footprint must stay outside EVERY predicted disc over the prediction
            # horizon (time-agnostic, conservative: the vehicle's own timing is never used to "slip past")
            # a stationary non-person object occupies its observed hull (checked above); the enclosing-circle
            # prediction is only meaningful for persons and moving objects
            static_object = not ob.person_like and ob.speed < 0.2 and ob.motion in ("STATIONARY", "UNKNOWN")
            if len(ob.pred_pos) and not static_object:
                dx = ob.pred_pos[None, :, 0] - poses[:, None, 0]
                dy = ob.pred_pos[None, :, 1] - poses[:, None, 1]
                c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
                lx, ly = dx * c + dy * s, -dx * s + dy * c
                ex = np.maximum(np.maximum(-fp.xr - lx, lx - fp.xf), 0.0)
                ey = np.maximum(np.abs(ly) - fp.hw, 0.0)
                gap = np.hypot(ex, ey) - ob.pred_r[None, :]
                gmin = float(gap.min())
                if gmin < cfg.occupancy_margin:
                    i, j = np.unravel_index(int(np.argmin(gap)), gap.shape)
                    reasons.append(f"ENTERS_PREDICTED_OCCUPANCY(#{ob.id} at +{j * ob.pred_dt:.1f} s, "
                                   f"gap {gmin:.2f} m)")
                if ob.speed > 0.2:
                    dyn += float(np.sum(np.exp(-np.maximum(gap.min(axis=1), 0.0) / 1.0))) * cfg.ds
        # drivable area
        if self.grid is not None:
            if strict:
                edge_fp = Footprint(fp.front, fp.rear, fp.half_width, fp.padding + cfg.road_edge_margin)
                cls = self.grid.classify(footprint_points(poses, edge_fp, 4))
                if np.any(cls == OUTSIDE):
                    reasons.append("OUTSIDE_MAP")
                if np.any(cls == KEEPOUT):
                    reasons.append("ENTERS_FOOTPATH_GRASS_OR_RESTRICTED_AREA")
                if np.any(cls == BUFFER):
                    reasons.append("ENTERS_FOOTPATH_OR_KERB_BUFFER")
            else:
                # lenient (Nav2 plan check): axle centres must be on the road or the kerb buffer
                axles = np.vstack([poses[:, :2], poses[:, :2] + np.column_stack([np.cos(poses[:, 2]),
                                                                                 np.sin(poses[:, 2])]) * 1.65])
                acls = self.grid.classify(axles)
                if np.any((acls == KEEPOUT) | (acls == OUTSIDE)):
                    reasons.append("AXLE_LEAVES_DRIVABLE_AREA")
        elif bypass:
            reasons.append("NO_DRIVABLE_AREA_MODEL")
        # opposing half of the carriageway outside a passing area
        if bypass and offsets is not None:
            far = np.abs(offsets) > self.geo.max_offset_outside_passing_area + 1e-6
            if np.any(far):
                inside = self.geo.in_passing_area(path[far])
                if not np.all(inside):
                    reasons.append("USES_OPPOSING_HALF_OUTSIDE_PERMITTED_PASSING_AREA")
        # kinematics
        k = curvature(path)
        kmax = float(np.max(np.abs(k))) if len(k) else 0.0
        cand.max_curvature = kmax
        if kmax > (1.0 + k_tol) / cfg.min_turning_radius:
            reasons.append(f"CURVATURE_LIMIT({kmax:.3f} > {1.0 / cfg.min_turning_radius:.3f} 1/m)")
        if cand.speed ** 2 * kmax > cfg.max_lateral_accel:
            reasons.append(f"LATERAL_ACCELERATION_LIMIT({cand.speed ** 2 * kmax:.2f} m/s^2)")
        if cand.speed > cfg.max_speed + 1e-6:
            reasons.append("SPEED_ABOVE_SIMULATION_CAP")
        if bypass:
            if not self.geo.bypass_allowed:
                reasons.append(f"MAP_BOUNDARY_UNCERTAIN(geometry status {self.geo.status})")
            zones = self.geo.zones_hit(footprint_points(poses, fp, 2))
            if zones:
                reasons.append("NO_BYPASS_ZONE(" + ",".join(sorted(set(zones))) + ")")
            if not ctx.sensors_ok:
                reasons.append("SENSOR_STATE_INSUFFICIENT(" + ",".join(ctx.sensor_reasons) + ")")
        cand.reasons = reasons
        cand.valid = not reasons
        cand.min_person_clearance, cand.min_obstacle_clearance = min_p, min_o
        if cand.valid:
            ds = cfg.ds
            dev = float(np.mean(np.abs(offsets))) if offsets is not None else 0.0
            clear = min(min_p, min_o)
            t = path_length(path) / max(cand.speed, 0.05) + (cfg.wait_time_estimate if cand.name == STOP else 0.0)
            terms = {
                "deviation": cfg.w_deviation * dev,
                "clearance": cfg.w_clearance / (min(clear, 10.0) + 0.1),
                "smoothness": cfg.w_smoothness * float(np.sum(k ** 2) * ds),
                "curvature": cfg.w_curvature * kmax,
                "time": cfg.w_time * t,
                "dynamic": cfg.w_dynamic * dyn,
                "rejoin": cfg.w_rejoin * (path_length(path[ret:]) if bypass else 0.0),
            }
            cand.terms = terms
            cand.cost = float(sum(terms.values()))
        return cand

    # ------------------------------------------------------------------ candidates
    def bypass_candidate(self, win: np.ndarray, l0: float, target: float, span: tuple[float, float, float, float],
                         speed: float, name: str) -> tuple[Candidate, np.ndarray]:
        cfg = self.cfg
        s = cumulative_s(win)
        s_min, s_max = span[0], span[1]
        in_end = max(s_min - cfg.pass_margin_before, cfg.min_transition_length)
        in_start = max(in_end - cfg.transition_length, 0.0)
        out_start = s_max + cfg.pass_margin_after
        out_end = out_start + cfg.transition_length
        offs = l0 + lateral_shift(s - in_start, max(in_end - in_start, 1e-3), target - l0)
        back = s >= out_start
        offs[back] = target - lateral_shift(s[back] - out_start, max(out_end - out_start, 1e-3), target)
        end = min(out_end + cfg.rejoin_tail, s[-1])
        keep = s <= end + 1e-6
        path = offset_path(win, offs)[keep]
        cand = Candidate(name, path, speed, offset=target)
        cand.return_start = int(np.searchsorted(s[keep], out_start))
        if out_end > s[-1] - 0.5:
            cand.valid = False
            cand.reasons = ["CANNOT_REJOIN_WITHIN_ROUTE_WINDOW"]
        return cand, offs[keep]

    def plan(self, obstacles: list[ObstacleView], ctx: Context, primary: Optional[ObstacleView]) -> list[Candidate]:
        """Evaluate KEEP_ROUTE, SLOW_FOLLOW, STOP_AND_WAIT and the best BYPASS_LEFT / BYPASS_RIGHT."""
        cfg = self.cfg
        win, s0, l0 = self.local_route(ctx)
        obstacles = self._nearby(obstacles, win)
        s = cumulative_s(win)
        base_offs = l0 - lateral_shift(s, max(cfg.transition_length, 1e-3), l0)
        route_path = offset_path(win, base_offs)
        out: list[Candidate] = []
        out.append(self.evaluate(Candidate(KEEP, route_path, cfg.max_speed), obstacles, base_offs, ctx, strict=False))
        out.append(self.evaluate(Candidate(SLOW, route_path, cfg.approach_speed), obstacles, base_offs, ctx,
                                 strict=False))
        # stop and wait: route up to the stand-off point before the primary obstacle
        stop_len = s[-1]
        if primary is not None:
            span = self.obstacle_span(win, primary)
            standoff = cfg.standoff_person if primary.person_like else cfg.standoff_object
            stop_len = max(span[0] - standoff - cfg.footprint.front, 0.0)
        keep = s <= stop_len + 1e-6
        stop_path = route_path[keep] if keep.sum() >= 2 else route_path[:2]
        stop = Candidate(STOP, stop_path, cfg.approach_speed, stop_s=float(s0 + stop_len))
        stop = self.evaluate(stop, [o for o in obstacles if primary is None or o.id != primary.id], base_offs[keep]
                             if keep.sum() >= 2 else base_offs[:2], ctx, strict=False)
        if not stop.valid:
            # the fallback must always be available: stopping is permitted even if the remaining
            # stretch is not perfect (the supervisor's stop zone still protects the cart)
            stop.reasons = [r for r in stop.reasons if r.startswith(("INTERSECTS", "PERSON_CLEARANCE"))]
            stop.valid = True
            stop.cost = 1e6
        out.append(stop)
        if primary is None:
            return out
        span = self.obstacle_span(win, primary)
        for name, sign in ((LEFT, 1.0), (RIGHT, -1.0)):
            best: Optional[Candidate] = None
            closest: Optional[Candidate] = None
            k = 1
            after_valid = 0
            while k * cfg.offset_step <= cfg.max_offset + 1e-9 and after_valid <= 2:
                if best is not None:
                    after_valid += 1
                target = sign * k * cfg.offset_step
                k += 1
                # skip offsets that obviously overlap the obstacle laterally
                if sign > 0 and target - cfg.footprint.hw < span[3] - 0.0 and target + cfg.footprint.hw > span[2]:
                    continue
                if sign < 0 and target + cfg.footprint.hw > span[2] and target - cfg.footprint.hw < span[3]:
                    continue
                cand, offs = self.bypass_candidate(win, l0, target, span, cfg.bypass_speed, name)
                if cand.reasons:            # structural failure (cannot rejoin within window)
                    if closest is None:
                        closest = cand
                    continue
                cand = self.evaluate(cand, obstacles, offs, ctx, strict=True, bypass=True)
                if cand.valid:
                    if best is None or cand.cost < best.cost:
                        best = cand
                elif closest is None or (len(cand.reasons), -cand.min_person_clearance) < \
                        (len(closest.reasons), -closest.min_person_clearance):
                    closest = cand
            if best is not None:
                out.append(best)
            elif closest is not None:
                out.append(closest)
            else:
                out.append(Candidate(name, np.zeros((0, 2)), cfg.bypass_speed, valid=False,
                                     reasons=["NO_LATERAL_SPACE"]))
        return out

    def validate_path(self, path: np.ndarray, speed: float, obstacles: list[ObstacleView], ctx: Context,
                      max_len: float = 25.0, object_clearance: Optional[float] = None) -> Candidate:
        """Apply the same swept-footprint constraints to Nav2's active plan (first ``max_len`` metres)."""
        pts = resample(np.asarray(path, dtype=float), self.cfg.ds)
        if len(pts) >= 2:
            ego = np.array(ctx.ego[:2])
            s_ego, _, _ = project(pts, ego)
            cs = cumulative_s(pts)
            pts = pts[(cs >= s_ego - 0.5) & (cs <= s_ego + max_len)]
        cand = Candidate("NAV2_PLAN", pts, speed)
        return self.evaluate(cand, self._nearby(obstacles, pts), None, ctx, strict=False, bypass=False,
                             object_clearance=object_clearance, curvature_tolerance=self.cfg.nav_curvature_tolerance)

    def _nearby(self, obstacles: list[ObstacleView], path: np.ndarray) -> list[ObstacleView]:
        """Only obstacles that can matter for this path (prediction included)."""
        if len(path) == 0:
            return obstacles
        lo, hi = path.min(axis=0) - self.cfg.nearby_margin, path.max(axis=0) + self.cfg.nearby_margin
        out = []
        for o in obstacles:
            pts = np.vstack([o.pos[None, :], o.pred_pos]) if len(o.pred_pos) else o.pos[None, :]
            if np.any(np.all((pts >= lo) & (pts <= hi), axis=1)):
                out.append(o)
        return out

    def visibility(self, lidar_xy: tuple[float, float], targets: np.ndarray, obstacles: list[ObstacleView],
                   exclude: Optional[int] = None) -> tuple[bool, str]:
        """Can the LiDAR see every target point (in range, line of sight not blocked by another obstacle)?"""
        if len(targets) == 0:
            return True, ""
        lx, ly = lidar_xy
        rng = np.hypot(targets[:, 0] - lx, targets[:, 1] - ly)
        if float(rng.max()) > self.cfg.visibility_range:
            return False, f"bypass corridor extends {rng.max():.1f} m from the LiDAR (> {self.cfg.visibility_range} m)"
        for ob in obstacles:
            if exclude is not None and ob.id == exclude:
                continue
            pts = ob.body_points()
            a = np.array([lx, ly])
            for t in targets[:: max(len(targets) // 12, 1)]:
                d = t - a
                L2 = float(d @ d) or 1e-9
                u = np.clip(((pts - a) @ d) / L2, 0.0, 1.0)
                proj = a + u[:, None] * d
                if np.any((np.hypot(*(pts - proj).T) < 0.15) & (u < 0.98)):
                    return False, f"line of sight blocked by #{ob.id} {ob.cls}"
        return True, ""

    def road_width_at(self, win: np.ndarray, span: tuple[float, float, float, float]) -> tuple[float, float]:
        """Free verified road on the left and right of the obstacle (from its body to the road edge)."""
        if self.grid is None:
            return 0.0, 0.0
        from .geometry import point_at
        sm = 0.5 * (span[0] + span[1])
        p, h = point_at(win, sm)
        n = np.array([-math.sin(h), math.cos(h)])
        left_edge = self.grid.lateral_free(p, n)
        right_edge = self.grid.lateral_free(p, -n)
        return max(left_edge - span[3], 0.0), max(right_edge + span[2], 0.0)


__all__ = ["KEEP", "SLOW", "STOP", "LEFT", "RIGHT", "PlannerConfig", "ObstacleView", "Candidate", "Context",
           "LocalPlanner", "ROAD"]
