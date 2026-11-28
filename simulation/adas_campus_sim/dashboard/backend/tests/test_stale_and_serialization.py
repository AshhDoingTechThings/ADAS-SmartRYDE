"""Stream health (missing / ok / stale), freshness gating and telemetry serialization."""
from __future__ import annotations

import json

from conftest import WORKSPACE, FakeGateway

from adas_dashboard.config.interfaces import load_interface_config
from adas_dashboard.schemas.scenarios import ScenarioRunStatus
from adas_dashboard.schemas.telemetry import TelemetrySnapshot
from adas_dashboard.services.telemetry_broadcaster import TelemetryBroadcaster
from adas_dashboard.services.telemetry_builder import TelemetryBuilder, stream_defs
from adas_dashboard.state_store import StateStore
from adas_dashboard.websocket_manager import WebSocketManager

CFG = load_interface_config(WORKSPACE / "config" / "dashboard_topics.yaml")


class FakeClock:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t


def _idle() -> ScenarioRunStatus:
    return ScenarioRunStatus(state="idle", run_id=None, scenario=None, started_wall_time=None, ended_wall_time=None,
                             exit_code=None, pid=None, passed=None, report_id=None, message="", enabled=False,
                             disabled_reason="test")


def _setup():
    clock = FakeClock()
    store = StateStore(stream_defs(CFG), clock=clock)
    builder = TelemetryBuilder(CFG, store, FakeGateway(), _idle, localization_max_std=0.8)
    return clock, store, builder


def _graph(store: StateStore) -> None:
    store.update("ros_graph", {"nodes": ["safety_supervisor", "gz_bridge", "amcl"]})
    store.update("ros_endpoints", {"services": {"arm": True}, "navigate_to_pose": True})


def test_health_missing_ok_stale():
    clock, store, _ = _setup()
    assert store.health("odometry").status == "missing"
    for i in range(5):
        clock.t += 0.033
        store.update("odometry", {"x": 1.0, "y": 2.0, "yaw": 0.0, "v": 0.4, "omega": 0.0, "frame": "odom",
                                  "child_frame": "base_footprint"}, source_stamp=12.5 + i)
    h = store.health("odometry")
    assert h.status == "ok" and h.source_stamp == 16.5 and h.message_count == 5
    assert h.rate_hz is not None and 25 < h.rate_hz < 35
    clock.t += CFG.streams["odometry"].stale_after_s + 0.01
    h = store.health("odometry")
    assert h.status == "stale" and h.rate_hz is None


def test_stale_values_are_not_reported_as_live():
    clock, store, builder = _setup()
    _graph(store)
    store.update("odometry", {"x": 1.0, "y": 2.0, "yaw": 0.0, "v": 0.42, "omega": 0.0, "frame": "odom",
                              "child_frame": "base_footprint"})
    store.update("steering_angle", 0.1)
    assert builder.vehicle().speed_mps == 0.42
    clock.t += 5.0
    _graph(store)
    v = builder.vehicle()
    assert v.speed_mps is None and v.steering_angle_rad is None and v.pose_odom is None


def test_event_driven_streams_never_go_stale():
    clock, store, builder = _setup()
    _graph(store)
    store.update("safety_state", "DISARMED")
    store.update("amcl_pose", {"x": 0, "y": 0, "yaw": 0, "std_xy": 0.12, "std_yaw": 0.05, "frame": "map"})
    clock.t += 600
    _graph(store)
    assert store.health("safety_state").status == "ok"
    assert builder.safety().state == "DISARMED"
    assert builder.vehicle().localization_std_m == 0.12 and builder.vehicle().localization_ok is True


def test_safety_state_hidden_when_supervisor_gone():
    _, store, builder = _setup()
    store.update("safety_state", "AUTONOMOUS_SIM")
    store.update("ros_graph", {"nodes": ["amcl"]})                     # supervisor not in the graph
    assert builder.safety().state is None
    assert builder.ros().state == "no_peers"


def test_gazebo_connected_follows_clock():
    clock, store, builder = _setup()
    assert builder.gazebo().connected is False
    store.update("clock", 42.0, 42.0)
    assert builder.gazebo().connected and builder.gazebo().sim_time_s == 42.0
    clock.t += 3.0
    g = builder.gazebo()
    assert not g.connected and "stale" in g.detail


def test_empty_detections_are_reported_as_empty():
    _, store, builder = _setup()
    store.update("perception_status", {"available": True, "reason": "", "model_path": "/some/where/model.pt",
                                       "task": "detect", "num_classes": 21, "class_names": ["A"]})
    store.update("detections", {"detections": [], "frame": "camera_optical_frame"}, 10.0)
    p = builder.perception()
    assert p.available is True and p.detections == [] and p.detections_stamp == 10.0
    assert p.model_name == "model.pt"                      # absolute path (user name) not exposed


def test_snapshot_serializes_and_round_trips():
    _, store, builder = _setup()
    _graph(store)
    store.update("scan", {"frame": "laser_frame", "n_beams": 480, "n_valid": 3, "min_range": 1.5,
                          "angle_min": -2.09, "angle_max": 2.09, "range_max": 12.0, "points": [(1.0, 2.0)],
                          "points_frame": "map", "laser_pose": None}, 5.0)
    snap = builder.snapshot()
    text = snap.model_dump_json()
    assert "NaN" not in text and "Infinity" not in text
    again = TelemetrySnapshot.model_validate(json.loads(text))
    assert again.sensors.scan is not None and again.sensors.scan.n_valid == 3


def test_broadcaster_emits_stale_event():
    clock, store, builder = _setup()
    mgr = WebSocketManager(1, 8, 1024)
    b = TelemetryBroadcaster(CFG, store, builder, mgr)
    b.tick()                                               # observes "missing"
    store.update("scan", {"frame": "laser_frame", "n_beams": 0, "n_valid": 0, "min_range": None, "angle_min": 0,
                          "angle_max": 0, "range_max": 12.0, "points": [], "points_frame": "laser_frame",
                          "laser_pose": None})
    b.tick()
    clock.t += 5.0
    b.tick()
    msgs = [e.message for e in store.recent_events()]
    assert any("/scan receiving" in m for m in msgs)
    assert any("/scan STALE" in m for m in msgs)


def test_scan_sequence_never_duplicated_for_new_clients():
    _, store, builder = _setup()
    b = TelemetryBroadcaster(CFG, store, builder, WebSocketManager(1, 8, 1024))
    store.update("scan", {"frame": "laser_frame", "n_beams": 1, "n_valid": 1, "min_range": 1.0, "angle_min": 0,
                          "angle_max": 0, "range_max": 12.0, "points": [(1.0, 0.0)], "points_frame": "map",
                          "laser_pose": None})
    greeting = [json.loads(m)["type"] for m in b.initial_messages()]
    assert "scan" not in greeting and greeting[:2] == ["hello", "telemetry"]
