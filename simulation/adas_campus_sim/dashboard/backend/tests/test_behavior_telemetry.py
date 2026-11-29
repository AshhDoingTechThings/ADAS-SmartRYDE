"""Behaviour-layer converters, telemetry section and geometry message (no ROS needed)."""
from __future__ import annotations

import json
from types import SimpleNamespace as NS

from test_stale_and_serialization import CFG, _setup

from adas_dashboard import ros_converters as conv
from adas_dashboard.schemas.telemetry import TelemetrySnapshot
from adas_dashboard.services.telemetry_broadcaster import TelemetryBroadcaster
from adas_dashboard.websocket_manager import WebSocketManager


def _p(x, y):
    return NS(x=x, y=y, z=0.0)


def behavior_msg(state="WAIT_FOR_CLEAR_PATH"):
    return NS(state=state, previous_state="ASSESS_BYPASS", time_in_state=3.21, decision="STOP_AND_WAIT",
              bypass_side="NONE", speed_cap=0.0, primary_obstacle_id=7, primary_obstacle_class="PERSON",
              primary_obstacle_distance=3.05, obstacle_in_route=True,
              explanation="Pedestrian detected in route -> Right bypass rejected: insufficient clearance",
              reasons=["CHECK_3_FAILED(x)"], left_bypass_status="REJECTED: ENTERS_FOOTPATH_OR_KERB_BUFFER",
              right_bypass_status="REJECTED: PERSON_CLEARANCE", rejoin_status="NOT_APPLICABLE",
              checklist=[NS(number=1, name="Sufficient verified road width", passed=True, detail="ok")],
              supervisor_state="AUTONOMOUS_SIM", distance_to_goal=21.44, bypasses_started=0, bypasses_completed=0,
              bypasses_aborted=0, bypasses_rejected=1)


def plan_msg():
    cand = NS(name="BYPASS_LEFT", path=[_p(60, 0), _p(66, 1.0)], valid=True, rejection_reasons=[], cost=1.234,
              min_person_clearance=1.4)
    bad = NS(name="BYPASS_RIGHT", path=[_p(60, 0), _p(66, -3.5)], valid=False,
             rejection_reasons=["ENTERS_FOOTPATH_OR_KERB_BUFFER"], cost=-1.0, min_person_clearance=-1.0)
    return NS(header=NS(frame_id="map"), candidates=[cand, bad], selected_index=0, selected_name="BYPASS_LEFT",
              nav2_plan_validated=True, nav2_plan_violations=[])


def tracks_msg():
    o = NS(id=7, semantic_class="PERSON", class_source="FUSED", class_confidence=0.93, person_possible=True,
           camera_confirmed=True, sensor_conflict=False, conflict_reason="", position=_p(66.0, -1.6), radius=0.24,
           distance=3.05, speed=0.02, motion="STATIONARY", tracking_confidence=0.9,
           predicted_positions=[_p(66.0, -1.6)], predicted_radii=[0.95])
    return NS(header=NS(frame_id="map"), obstacles=[o], lidar_ok=True, camera_ok=True, localization_ok=True,
              calibration_valid=True, calibration_status="SIMULATION ONLY: accepted", camera_sources=["CAMERA_YOLO"])


def route_msg():
    poses = [NS(pose=NS(position=_p(x, 0.0))) for x in range(50, 89)]
    return NS(has_route=True, destination_id=1, route_version=3, replan_count=2, progress=0.42, distance_remaining=21.4,
              deviation_from_original=0.08, destination_preserved=True, navigation_status="ACTIVE",
              geometry_status="SIMULATION_GROUND_TRUTH", route_length=38.0, original_route=NS(poses=poses))


def test_converters_are_verbatim():
    b = conv.behavior_state(behavior_msg())
    assert b["state"] == "WAIT_FOR_CLEAR_PATH" and b["speed_cap_mps"] == 0.0 and b["primary_obstacle_id"] == 7
    assert b["counters"]["bypasses_rejected"] == 1 and b["checklist"][0]["passed"] is True
    lp = conv.local_plan(plan_msg())
    assert lp["candidates"][0]["selected"] and lp["candidates"][1]["cost"] is None
    assert lp["candidates"][1]["min_person_clearance_m"] is None          # -1 sentinel -> no data
    t = conv.tracked_obstacles(tracks_msg())
    assert t["obstacles"][0]["predicted"] == (66.0, -1.6, 0.95) and t["health"]["calibration_valid"]
    r = conv.route_state(route_msg(), 10)
    assert len(r["original_route"]) == 10 and r["route_version"] == 3


def test_no_primary_obstacle_means_no_distance():
    m = behavior_msg("FOLLOW_GLOBAL_ROUTE")
    m.primary_obstacle_id, m.primary_obstacle_class = 0, ""
    b = conv.behavior_state(m)
    assert b["primary_obstacle_id"] is None and b["primary_obstacle_distance_m"] is None


def test_section_unavailable_until_behavior_state_received():
    _, _store, builder = _setup()
    beh = builder.behavior()
    assert not beh.available and beh.state is None and "no /behavior/state" in beh.detail
    assert beh.obstacles == [] and beh.route is None


def test_section_reports_fresh_data_and_goes_stale():
    clock, store, builder = _setup()
    store.update("behavior_state", conv.behavior_state(behavior_msg()))
    store.update("local_plan", conv.local_plan(plan_msg()))
    store.update("tracked_obstacles", conv.tracked_obstacles(tracks_msg()))
    store.update("route_state", conv.route_state(route_msg()))
    beh = builder.behavior()
    assert beh.available and beh.state == "WAIT_FOR_CLEAR_PATH" and beh.selected_candidate == "BYPASS_LEFT"
    assert beh.obstacles[0].primary and beh.route is not None and beh.route.replan_count == 2
    assert beh.perception_health is not None and beh.perception_health.camera_sources == ["CAMERA_YOLO"]
    clock.t += CFG.streams["behavior_state"].stale_after_s + 0.1
    beh = builder.behavior()
    assert not beh.available and beh.state is None and "stale" in beh.detail


def test_snapshot_and_geometry_message_serialise():
    _, store, builder = _setup()
    store.update("behavior_state", conv.behavior_state(behavior_msg()))
    store.update("local_plan", conv.local_plan(plan_msg()))
    store.update("tracked_obstacles", conv.tracked_obstacles(tracks_msg()))
    store.update("route_state", conv.route_state(route_msg()))
    TelemetrySnapshot.model_validate_json(builder.snapshot().model_dump_json())
    bc = TelemetryBroadcaster(CFG, store, builder, WebSocketManager(4, 16, 4096))
    geo = json.loads(bc.behavior_geometry_message() or "{}")
    assert geo["type"] == "behavior_geometry" and geo["frame"] == "map"
    assert [c["name"] for c in geo["candidates"]] == ["BYPASS_LEFT", "BYPASS_RIGHT"]
    assert geo["tracks"][0]["primary"] and len(geo["original_route"]) == 39


def test_geometry_message_absent_without_fresh_streams():
    _, store, builder = _setup()
    bc = TelemetryBroadcaster(CFG, store, builder, WebSocketManager(4, 16, 4096))
    assert bc.behavior_geometry_message() is None
