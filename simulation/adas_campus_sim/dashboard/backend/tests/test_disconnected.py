"""ROS-disconnected mode: explicit unavailable state, no invented values, commands fail loudly."""
from __future__ import annotations

from conftest import FakeGateway


def test_snapshot_without_ros_has_no_live_values(make_client):
    c = make_client(FakeGateway(available_flag=False))
    s = c.get("/api/telemetry/snapshot").json()
    assert s["ros"]["state"] == "unavailable"
    assert s["gazebo"]["connected"] is False
    v = s["vehicle"]
    for key in ("pose_map", "pose_odom", "speed_mps", "steering_angle_rad", "throttle", "brake",
                "localization_std_m"):
        assert v[key] is None, key
    assert s["safety"]["state"] is None
    assert s["navigation"]["status"] == "unavailable"
    assert s["perception"]["available"] is None and s["perception"]["detections"] == []
    assert s["sensors"]["imu"] is None and s["sensors"]["scan"] is None
    assert all(h["status"] == "missing" for h in s["streams"])
    assert s["simulation_only"] is True and s["mode"] == "live"


def test_status_endpoints_respond_when_disconnected(make_client):
    c = make_client(FakeGateway(available_flag=False))
    for path in ("/api/vehicle/status", "/api/sensors/status", "/api/navigation/status", "/api/safety/status",
                 "/api/scenarios"):
        r = c.get(path)
        assert r.status_code == 200, path
        assert r.json().get("ros", {"state": "unavailable"})["state"] == "unavailable"


def test_commands_fail_explicitly_when_disconnected(make_client):
    gw = FakeGateway(available_flag=False)
    c = make_client(gw)
    r = c.post("/api/safety/estop", json={})
    assert r.status_code == 503
    body = r.json()
    assert body["called"] is False and body["success"] is False and "unavailable" in body["message"]
    r = c.post("/api/navigation/goal", json={"waypoint": "A_BLOCK_GATE", "confirm": True})
    assert r.status_code == 503 and r.json()["accepted"] is False


def test_camera_endpoint_404_without_frames(make_client):
    c = make_client(FakeGateway(available_flag=False))
    assert c.get("/api/camera/camera.jpg").status_code == 404
    assert c.get("/api/camera/../../x.jpg").status_code == 404
