"""Local planner + pedestrian decision state machine tests (synthetic 6 m road, no ROS)."""
import math

import numpy as np
import pytest

from adas_behavior_planner.decision import (APPROACH, ASSESS, BYP_L, BYP_R, DETECTED, ESTOP, FOLLOW, GOAL, PASSING,
                                            PSTOP, REJOIN, WAIT, YIELD, DecisionConfig, Inputs, PedestrianBehavior)
from adas_behavior_planner.drivable import BUFFER, KEEPOUT, ROAD, DrivableGrid, GeometryConfig, Zone
from adas_behavior_planner.geometry import Footprint, curvature, project, rect_point_distance, resample
from adas_behavior_planner.local_planner import (KEEP, LEFT, RIGHT, SLOW, STOP, Context, LocalPlanner, ObstacleView,
                                                 PlannerConfig)

RES, OX, OY = 0.2, -10.0, -10.0


def road_grid(width=6.0, buffer=0.6, length=120.0):
    nx, ny = int((length + 20) / RES), int(20 / RES)
    y = OY + (np.arange(ny) + 0.5) * RES
    cls = np.full((ny, nx), KEEPOUT, dtype=np.int8)
    cls[np.abs(y) < width / 2 + buffer, :] = BUFFER
    cls[np.abs(y) < width / 2, :] = ROAD
    return DrivableGrid.from_array(cls, RES, (OX, OY))


def geometry(zones=None, status="SIMULATION_GROUND_TRUTH"):
    passing = [Zone("ALL", "PASSING_AREA", np.array([[-5, -4], [125, -4], [125, 4], [-5, 4]]))]
    return GeometryConfig(status=status, no_bypass_zones=zones or [], passing_areas=passing)


ROUTE = resample(np.array([[0.0, 0.0], [100.0, 0.0]]), 0.5)


def person(i, x, y, *, moving=None, stationary_time=20.0, cls="PERSON", camera=True, conflict="", conf=0.95,
           track_conf=0.95, std=0.08, motion=None):
    v = np.zeros(2) if moving is None else np.array(moving, float)
    spd = float(np.hypot(*v))
    m = motion or ("STATIONARY" if spd < 0.2 else "CROSSING")
    dt = 0.5
    preds = np.array([[x + v[0] * k * dt, y + v[1] * k * dt] for k in range(17)])
    radii = np.array([0.25 + 2 * std + min(0.3 * k * dt, 0.6) for k in range(17)])
    return ObstacleView(i, cls, cls in ("PERSON", "UNKNOWN") or bool(conflict), np.array([x, y], float), v, 0.25,
                        np.zeros((0, 2)), motion=m, speed=spd, stationary_time=stationary_time if spd < 0.2 else 0.0,
                        position_std=std, tracking_confidence=track_conf, class_confidence=conf if cls != "UNKNOWN"
                        else 0.0, camera_confirmed=camera and cls != "UNKNOWN", conflict=bool(conflict),
                        conflict_reason=conflict, pred_dt=dt, pred_pos=preds, pred_r=radii)


def lane_change(x0, x_end, segments):
    """Smooth path along +x: segments = [(x_start, x_stop, y_from, y_to)] with cosine blends, else hold."""
    xs = np.arange(x0, x_end + 1e-9, 0.25)
    ys = np.zeros_like(xs)
    for xa, xb, ya, yb in segments:
        m = xs >= xa
        f = np.clip((xs[m] - xa) / (xb - xa), 0, 1)
        ys[m] = ya + (yb - ya) * (0.5 - 0.5 * np.cos(np.pi * f))
    return np.column_stack([xs, ys])


def planner(**kw):
    return LocalPlanner(PlannerConfig(**kw), road_grid(), geometry())


def ctx(x=10.0, y=0.0, yaw=0.0, ok=True):
    return Context((x, y, yaw), ROUTE, sensors_ok=ok, sensor_reasons=[] if ok else ["LIDAR_UNHEALTHY"],
                   lidar_xy=(x + 2.1, y))


# ------------------------------------------------------------------ geometry
def test_rect_distance_and_curvature():
    fp = Footprint(2.1, 0.4, 0.65, 0.0)
    poses = np.array([[0.0, 0.0, 0.0]])
    d = rect_point_distance(poses, np.array([[3.1, 0.0], [0.0, 1.65], [1.0, 0.0]]), fp)[0]
    assert d == pytest.approx([1.0, 1.0, 0.0])
    a = np.linspace(0, math.pi / 2, 50)
    arc = np.column_stack([5 * np.cos(a), 5 * np.sin(a)])
    k = curvature(arc)[2:-2]
    assert np.allclose(np.abs(k), 0.2, atol=0.01)


def test_project_signed_lateral():
    s, lat, _ = project(ROUTE, np.array([20.0, 1.5]))
    assert s == pytest.approx(20.0) and lat == pytest.approx(1.5)
    assert project(ROUTE, np.array([20.0, -1.0]))[1] == pytest.approx(-1.0)


# ------------------------------------------------------------------ hard constraints
def test_clear_road_keep_route_valid():
    c = {c.name: c for c in planner().plan([], ctx(), None)}
    assert c[KEEP].valid and c[SLOW].valid and c[STOP].valid


def test_person_in_lane_invalidates_keep_route():
    p = person(1, 22.0, 0.0)
    c = {c.name: c for c in planner().plan([p], ctx(), p)}
    assert not c[KEEP].valid and any(r.startswith("INTERSECTS_PERSON") for r in c[KEEP].reasons)
    assert c[STOP].valid


def test_offset_person_gives_valid_left_bypass_only():
    p = person(1, 22.0, -1.6)
    c = {c.name: c for c in planner().plan([p], ctx(), p)}
    assert c[LEFT].valid, c[LEFT].reasons
    assert c[LEFT].min_person_clearance >= 1.0
    assert not c[RIGHT].valid
    assert any("FOOTPATH" in r or "OUTSIDE" in r or "PERSON" in r or "LATERAL" in r for r in c[RIGHT].reasons)
    # swept footprint of the selected bypass stays on the white road
    assert c[LEFT].max_curvature <= 1.05 / 3.2


def test_centred_person_no_side_has_enough_width():
    p = person(1, 22.0, 0.0)
    c = {c.name: c for c in planner().plan([p], ctx(), p)}
    assert not c[LEFT].valid and not c[RIGHT].valid


def test_low_cost_never_overrides_hard_constraint():
    p = person(1, 22.0, -1.6)
    pl = planner(w_deviation=0.0, w_clearance=0.0, w_smoothness=0.0, w_curvature=0.0, w_time=0.0, w_rejoin=0.0)
    c = {c.name: c for c in pl.plan([p], ctx(), p)}
    assert not c[RIGHT].valid and math.isinf(c[RIGHT].cost)


def test_predicted_occupancy_blocks_bypass_of_walking_person():
    p = person(1, 22.0, -2.0, moving=(0.0, 0.8))   # walks into the left corridor
    c = {c.name: c for c in planner().plan([p], ctx(), p)}
    assert not c[LEFT].valid
    assert any("PREDICTED" in r or "PERSON" in r for r in c[LEFT].reasons)


def test_sensor_state_invalidates_bypass():
    p = person(1, 22.0, -1.6)
    c = {c.name: c for c in planner().plan([p], ctx(ok=False), p)}
    assert not c[LEFT].valid and any(r.startswith("SENSOR_STATE") for r in c[LEFT].reasons)


def test_uncertain_map_disables_bypass():
    pl = LocalPlanner(PlannerConfig(), road_grid(), geometry(status="VISUAL REFERENCE ONLY"))
    p = person(1, 22.0, -1.6)
    c = {c.name: c for c in pl.plan([p], ctx(), p)}
    assert not c[LEFT].valid and any("MAP_BOUNDARY_UNCERTAIN" in r for r in c[LEFT].reasons)


def test_no_bypass_zone_rejects():
    zone = Zone("JUNCTION", "INTERSECTION", np.array([[24, -5], [40, -5], [40, 5], [24, 5]]))
    pl = LocalPlanner(PlannerConfig(), road_grid(), geometry([zone]))
    p = person(1, 22.0, -1.6)
    c = {c.name: c for c in pl.plan([p], ctx(), p)}
    assert not c[LEFT].valid and any("NO_BYPASS_ZONE" in r for r in c[LEFT].reasons)


def test_opposing_half_outside_passing_area_rejected():
    g = GeometryConfig(status="SIMULATION_GROUND_TRUTH", passing_areas=[])
    pl = LocalPlanner(PlannerConfig(), road_grid(), g)
    p = person(1, 22.0, -1.2)                       # needs > 0.5 m offset -> opposing half of the road
    c = {c.name: c for c in pl.plan([p], ctx(), p)}
    assert not c[LEFT].valid and any("OPPOSING" in r for r in c[LEFT].reasons)


def test_narrow_road_rejects_both_sides():
    pl = LocalPlanner(PlannerConfig(), road_grid(width=3.6), geometry())
    p = person(1, 22.0, 0.3)
    c = {c.name: c for c in pl.plan([p], ctx(), p)}
    assert not c[LEFT].valid and not c[RIGHT].valid


def test_validate_path_detects_plan_through_person():
    p = person(1, 22.0, 0.0)
    pl = planner()
    bad = pl.validate_path(ROUTE, 0.3, [p], ctx())
    assert not bad.valid
    around = resample(np.array([[10, 0], [15, 0], [20, 2.2], [24, 2.2], [30, 0], [40, 0]], float), 0.25)
    good = pl.validate_path(around, 0.3, [person(1, 22.0, -0.4)], ctx())
    assert good.min_person_clearance > 0.5


# ------------------------------------------------------------------ state machine
def make_behavior():
    return PedestrianBehavior(planner(), DecisionConfig(assess_confirm_ticks=3))


def tick(b, t, obstacles, x=10.0, y=0.0, speed=0.0, sup="AUTONOMOUS_SIM", nav="ACTIVE", active=None, **health):
    inp = Inputs(now=t, ego=(x, y, 0.0), speed=speed, supervisor_state=sup, has_route=True, navigation_status=nav,
                 original_route=ROUTE, active_route=ROUTE if active is None else active, destination_id=1,
                 distance_to_goal=90.0 - x, obstacles=obstacles, lidar_xy=(x + 2.1, y), **health)
    return b.step(inp)


def test_clear_road_follows_at_max_speed():
    b = make_behavior()
    out = tick(b, 0.0, [])
    assert out.state == FOLLOW and out.speed_cap == pytest.approx(0.5) and not out.hold


def test_static_person_far_away_reduces_speed_then_stops_at_standoff():
    b = make_behavior()
    p = person(1, 22.0, 0.0, stationary_time=0.5)
    out = tick(b, 0.0, [p], speed=0.5)
    assert out.state in (DETECTED, APPROACH, YIELD)
    out = tick(b, 0.1, [p], speed=0.5)
    assert out.state == APPROACH and out.speed_cap <= 0.30 + 1e-9
    # bumper (x + 2.1) ends up 3 m before the body -> stop
    out = tick(b, 0.2, [p], x=22.0 - 0.25 - 3.0 - 2.1, speed=0.2)
    assert out.speed_cap == 0.0 and out.hold


def test_moving_pedestrian_triggers_yield_never_bypass():
    b = make_behavior()
    p = person(1, 18.0, -1.0, moving=(0.0, 0.8))
    states = []
    for k in range(30):
        out = tick(b, 0.1 * k, [p], speed=0.0)
        states.append(out.state)
        assert out.speed_cap == 0.0 or out.state in (FOLLOW, DETECTED)
    assert YIELD in states or WAIT in states
    assert not any(s in (BYP_L, BYP_R) for s in states)


def test_unknown_object_waits_with_reason():
    b = make_behavior()
    u = person(1, 18.0, -1.6, cls="UNKNOWN", camera=False)
    for k in range(20):
        out = tick(b, 0.1 * k, [u], x=18.0 - 0.25 - 3.0 - 2.1, speed=0.0)
    assert out.state == WAIT and out.hold
    assert any("UNCLASSIFIED" in r for r in out.reasons)
    assert "Bypass not permitted" in out.explanation


def test_group_never_bypassed():
    b = make_behavior()
    g = [person(1, 18.0, -2.0), person(2, 18.4, 0.8)]          # 2.3 m gap: the cart would "fit" between them
    for k in range(20):
        out = tick(b, 0.1 * k, g, x=18.0 - 0.25 - 3.0 - 2.1)
    assert out.state == WAIT and "GROUP_OF_PEDESTRIANS" in out.reasons


def test_conflicting_perception_is_conservative():
    b = make_behavior()
    c = person(1, 18.0, -1.6, cls="STATIC_OBSTACLE", conflict="STATIC_OBSTACLE label but LiDAR motion 0.30 m/s")
    for k in range(20):
        out = tick(b, 0.1 * k, [c], x=18.0 - 0.25 - 3.0 - 2.1)
    assert out.state in (WAIT, YIELD) and out.hold
    assert any("CONFLICTING_PERCEPTION" in r for r in out.reasons)


def test_isolated_static_person_bypass_left_full_cycle():
    b = make_behavior()
    p = person(1, 22.0, -1.6)
    x_stop = 22.0 - 0.25 - 3.0 - 2.1
    out = None
    for k in range(10):
        out = tick(b, 0.1 * k, [p], x=x_stop, speed=0.0)
    assert out.state == BYP_L, (out.state, out.reasons, out.explanation)
    assert b.counters["bypasses_started"] == 1
    assert out.keepout_discs and out.keepout_polygons
    # Nav2 has not replanned yet (active plan = original route through the person) -> hold
    assert out.speed_cap == 0.0 and "WAITING_FOR_VALIDATED_NAV2_PLAN" in out.reasons
    # Nav2 replans on the left -> validated -> bypass speed
    left = lane_change(x_stop, 60.0, [(x_stop + 0.3, 21.3, 0.0, 1.0), (25.5, 33.0, 1.0, 0.0)])
    out = tick(b, 1.2, [p], x=x_stop, speed=0.0, active=left)
    assert out.nav2_plan_valid, out.nav2_violations
    assert out.speed_cap == pytest.approx(0.3)
    out = tick(b, 5.0, [p], x=19.5, y=0.9, speed=0.3, active=left)
    assert out.state == PASSING
    out = tick(b, 9.0, [p], x=23.5, y=1.0, speed=0.3, active=left)
    assert out.state == REJOIN and out.rejoin_status == "IN_PROGRESS"
    out = tick(b, 20.0, [p], x=33.0, y=0.1, speed=0.3, active=left)
    assert out.state == FOLLOW and b.counters["bypasses_completed"] == 1
    assert out.speed_cap == pytest.approx(0.5)


def test_mirror_case_bypasses_right():
    b = make_behavior()
    p = person(1, 22.0, 1.6)
    for k in range(10):
        out = tick(b, 0.1 * k, [p], x=22.0 - 0.25 - 3.0 - 2.1)
    assert out.state == BYP_R


def test_pedestrian_stepping_into_bypass_cancels():
    b = make_behavior()
    p = person(1, 22.0, -1.6)
    x_stop = 22.0 - 0.25 - 3.0 - 2.1
    for k in range(10):
        tick(b, 0.1 * k, [p], x=x_stop)
    assert b.state == BYP_L
    walking = person(1, 22.0, -1.2, moving=(0.0, 0.8))
    out = tick(b, 1.5, [walking], x=x_stop + 1.0, speed=0.3)
    assert out.state == YIELD and out.speed_cap == 0.0 and out.hold
    assert any("PEDESTRIAN_STARTED_MOVING" in r for r in out.reasons)
    assert b.counters["bypasses_aborted"] == 1


def test_oncoming_vehicle_blocks_bypass():
    b = make_behavior()
    p = person(1, 22.0, -1.6)
    car = ObstacleView(2, "VEHICLE", False, np.array([34.0, 1.8]), np.array([-0.8, 0.0]), 1.3,
                       np.array([[32.8, 1.2], [35.2, 1.2], [35.2, 2.4], [32.8, 2.4]]), motion="MOVING_TOWARDS",
                       speed=0.8, tracking_confidence=0.95, class_confidence=0.9, camera_confirmed=True,
                       pred_dt=0.5, pred_pos=np.array([[34.0 - 0.4 * k, 1.8] for k in range(17)]),
                       pred_r=np.full(17, 1.5))
    for k in range(10):
        out = tick(b, 0.1 * k, [p, car], x=22.0 - 0.25 - 3.0 - 2.1)
    assert out.state == WAIT
    assert "VEHICLE" in out.left_status or any(r.startswith("CHECK_7_FAILED") for r in out.reasons), out.left_status


@pytest.mark.parametrize("health,reason", [({"camera_ok": False}, "CAMERA_PERCEPTION_UNAVAILABLE"),
                                           ({"calibration_valid": False}, "CAMERA_CALIBRATION_NOT_VALID")])
def test_camera_problems_reject_bypass(health, reason):
    b = make_behavior()
    p = person(1, 22.0, -1.6)
    for k in range(10):
        out = tick(b, 0.1 * k, [p], x=22.0 - 0.25 - 3.0 - 2.1, **health)
    assert out.state == WAIT and reason in out.reasons


def test_lidar_failure_is_protective_stop():
    b = make_behavior()
    out = tick(b, 0.0, [person(1, 22.0, -1.6)], lidar_ok=False)
    assert out.state == PSTOP and out.speed_cap == 0.0


def test_supervisor_states_override_everything():
    b = make_behavior()
    p = person(1, 22.0, -1.6)
    for k in range(10):
        tick(b, 0.1 * k, [p], x=22.0 - 0.25 - 3.0 - 2.1)
    assert b.state == BYP_L
    out = tick(b, 1.1, [p], sup="EMERGENCY_STOP")
    assert out.state == ESTOP and out.speed_cap == 0.0 and b.counters["bypasses_aborted"] == 1
    out = tick(b, 1.2, [p], sup="SENSOR_FAULT")
    assert out.state == PSTOP
    out = tick(b, 1.3, [], sup="AUTONOMOUS_SIM")
    assert out.state == FOLLOW


def test_goal_reached_state():
    b = make_behavior()
    out = tick(b, 0.0, [], nav="SUCCEEDED")
    assert out.state == GOAL


def test_obstacle_clears_resume_requests_replan_for_stale_detour():
    b = make_behavior()
    p = person(1, 18.0, 0.0)
    x_stop = 18.0 - 0.25 - 3.0 - 2.1
    for k in range(10):
        tick(b, 0.1 * k, [p], x=x_stop)
    assert b.state == WAIT
    detour = lane_change(x_stop, 60.0, [(x_stop + 0.5, 17.0, 0.0, 2.2), (21.0, 28.0, 2.2, 0.0)])
    for k in range(25):
        out = tick(b, 2.0 + 0.1 * k, [], x=x_stop, active=detour)
        if out.state == FOLLOW:
            break
    assert out.state == FOLLOW and out.request_replan


def test_speed_cap_never_exceeds_simulation_limit():
    b = PedestrianBehavior(planner(), DecisionConfig(max_speed=0.5, approach_speed=0.9, bypass_speed=0.9))
    out = tick(b, 0.0, [person(1, 30.0, 0.0, stationary_time=0.1)], speed=0.5)
    out = tick(b, 0.1, [person(1, 30.0, 0.0, stationary_time=0.2)], speed=0.5)
    assert out.speed_cap <= 0.5


def test_static_vehicle_uses_validated_global_replan():
    b = make_behavior()
    car = ObstacleView(5, "VEHICLE", False, np.array([30.0, -1.7]), np.zeros(2), 1.0,
                       np.array([[27.9, -0.8], [32.1, -0.8], [32.1, -2.6], [27.9, -2.6]]), motion="STATIONARY",
                       speed=0.0, stationary_time=10.0, tracking_confidence=0.95, class_confidence=0.9,
                       camera_confirmed=True, pred_dt=0.5, pred_pos=np.tile([30.0, -1.7], (17, 1)),
                       pred_r=np.full(17, 1.2))
    out = tick(b, 0.0, [car], x=15.0, speed=0.5)
    out = tick(b, 0.1, [car], x=15.0, speed=0.5)
    assert out.state == APPROACH and out.speed_cap < 0.5        # plan still through the car -> stop profile
    replanned = lane_change(15.0, 60.0, [(19.0, 26.5, 0.0, 1.4), (33.0, 40.0, 1.4, 0.0)])
    out = tick(b, 0.2, [car], x=15.0, speed=0.3, active=replanned)
    assert out.state == APPROACH and out.speed_cap == pytest.approx(0.3)
    assert "GLOBAL_REPLAN_AROUND_STATIC_OBSTACLE_VALIDATED" in out.reasons


def test_static_barrier_occupancy_is_its_hull_not_an_enclosing_circle():
    """A 3.2 m barrier leaves a 2.8 m gap; a plan through the gap must not fail on a 1.6 m enclosing disc."""
    hull = np.array([[29.85, -3.0], [30.15, -3.0], [30.15, 0.2], [29.85, 0.2]])
    barrier = ObstacleView(9, "STATIC_OBSTACLE", False, np.array([30.0, -1.4]), np.zeros(2), 1.6, hull,
                           motion="STATIONARY", speed=0.0, stationary_time=20.0, tracking_confidence=0.9,
                           class_confidence=0.9, camera_confirmed=True, pred_dt=0.5,
                           pred_pos=np.tile([30.0, -1.4], (17, 1)), pred_r=np.full(17, 1.9))
    gap_path = lane_change(10.0, 60.0, [(20.0, 27.0, 0.0, 1.4), (33.0, 40.0, 1.4, 0.0)])
    res = planner().validate_path(gap_path, 0.3, [barrier], ctx(), object_clearance=0.4)
    assert res.valid, res.reasons
    assert res.min_obstacle_clearance >= 0.4


def test_person_within_clearance_distance_of_the_route_is_relevant():
    """Body 1.4 m off the route: the cart's footprint (0.7 m) would pass at 0.7 m < 1.0 m clearance."""
    b = make_behavior()
    p = person(1, 25.0, -1.65, std=0.1)
    out = tick(b, 0.0, [p], x=10.0, speed=0.5)
    out = tick(b, 0.1, [p], x=10.0, speed=0.5)
    assert out.obstacle_in_route and out.state in (APPROACH, ASSESS, YIELD)
    far = person(2, 25.0, -3.6)                      # on the footpath: not in the corridor
    b2 = make_behavior()
    out = tick(b2, 0.0, [far], x=10.0, speed=0.5)
    assert out.state == FOLLOW


def test_static_pass_clearance_hysteresis():
    """Start needs >= 0.4 m; an already validated pass continues down to 0.3 m; below that it stops."""
    def car():
        return ObstacleView(5, "VEHICLE", False, np.array([30.0, -1.7]), np.zeros(2), 1.0,
                            np.array([[27.9, -0.8], [32.1, -0.8], [32.1, -2.6], [27.9, -2.6]]), motion="STATIONARY",
                            speed=0.0, stationary_time=10.0, tracking_confidence=0.95, class_confidence=0.9,
                            camera_confirmed=True, pred_dt=0.5, pred_pos=np.tile([30.0, -1.7], (17, 1)),
                            pred_r=np.full(17, 1.2))

    def path(offset):   # footprint edge (hw 0.7) offset-0.7 from y = 0 -> clearance to the car face (-0.8)
        return lane_change(15.0, 60.0, [(19.0, 26.5, 0.0, offset), (33.5, 41.0, offset, 0.0)])

    b = make_behavior()
    tick(b, 0.0, [car()], x=15.0, speed=0.5)
    out = tick(b, 0.1, [car()], x=15.0, speed=0.4, active=path(-0.8 + 0.7 + 0.35 + 0.05 + 0.3))   # ~0.65 m
    assert "GLOBAL_REPLAN_AROUND_STATIC_OBSTACLE_VALIDATED" in out.reasons
    tight = path(-0.8 + 0.7 + 0.05 + 0.35)            # ~0.35 m: below the start limit, above the continue limit
    out = tick(b, 0.2, [car()], x=15.0, speed=0.3, active=tight)
    assert "GLOBAL_REPLAN_AROUND_STATIC_OBSTACLE_VALIDATED" in out.reasons
    b2 = make_behavior()
    tick(b2, 0.0, [car()], x=15.0, speed=0.5)
    out = tick(b2, 0.1, [car()], x=15.0, speed=0.4, active=tight)
    assert "WAITING_FOR_VALID_GLOBAL_REPLAN" in out.reasons    # a new pass needs >= 0.4 m


def test_camera_only_uncertainty_does_not_widen_the_corridor_over_the_verge():
    b = make_behavior()
    verge = person(1, 25.0, 3.8, std=1.8)            # camera-only person on the verge, sigma 1.8 m
    out = tick(b, 0.0, [verge], x=10.0, speed=0.5)
    assert out.state == FOLLOW and out.speed_cap == pytest.approx(0.5)
