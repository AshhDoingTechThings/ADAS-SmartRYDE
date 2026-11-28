"""Navigation goal validation (real keep-out mask) and the NavigateToPose path."""
from __future__ import annotations

import math

import pytest
from conftest import FakeGateway, ctx_of
from pydantic import ValidationError

from adas_dashboard.ros_executor import GoalOutcome
from adas_dashboard.schemas.commands import NavGoalRequest


def test_waypoints_validate(client):
    for wp in ("WEST_START", "A_BLOCK_GATE", "C_BLOCK_DROPOFF", "SPUR_MID"):
        r = client.post("/api/navigation/goal/validate", json={"waypoint": wp})
        assert r.status_code == 200 and r.json()["valid"], wp


def test_unknown_waypoint_rejected(client):
    v = client.post("/api/navigation/goal/validate", json={"waypoint": "SECRET_BASE"}).json()
    assert v["valid"] is False and "unknown waypoint" in v["reason"]


@pytest.mark.parametrize("x,y,why", [(30.0, -20.0, "drivable"),   # inside A-BLOCK [placeholder building]
                                      (500.0, 500.0, "outside the map"),
                                      (60.0, 2.8, "drivable")])     # 0.2 m from the road edge (< clearance)
def test_off_road_targets_rejected(client, x, y, why):
    v = client.post("/api/navigation/goal/validate", json={"x": x, "y": y}).json()
    assert v["valid"] is False and why in v["reason"]


def test_road_centre_target_valid(client):
    v = client.post("/api/navigation/goal/validate", json={"x": 60.0, "y": 0.0, "yaw": 0.0}).json()
    assert v["valid"] is True and v["frame"] == "map"


def test_request_shape_validation(client):
    assert client.post("/api/navigation/goal/validate", json={"waypoint": "A_BLOCK_GATE", "x": 1, "y": 1}
                       ).status_code == 422
    assert client.post("/api/navigation/goal/validate", json={"x": 1}).status_code == 422
    assert client.post("/api/navigation/goal/validate", json={"x": 1, "y": 1, "yaw": 99}).status_code == 422
    assert client.post("/api/navigation/goal/validate", json={"waypoint": "../etc"}).status_code == 422
    assert client.post("/api/navigation/goal/validate", json={"x": 1, "y": 1, "speed": 3}).status_code == 422
    with pytest.raises(ValidationError):
        NavGoalRequest(x=math.nan, y=0.0)


def test_goal_requires_confirmation(client, fake_gateway):
    r = client.post("/api/navigation/goal", json={"waypoint": "A_BLOCK_GATE"})
    assert r.status_code == 428 and fake_gateway.calls == []


def test_invalid_goal_never_reaches_nav2(client, fake_gateway):
    r = client.post("/api/navigation/goal", json={"x": 30.0, "y": -20.0, "confirm": True})
    assert r.status_code == 422 and r.json()["accepted"] is False
    assert fake_gateway.calls == []


def test_goal_sent_with_map_coordinates(client, fake_gateway):
    r = client.post("/api/navigation/goal", json={"waypoint": "C_BLOCK_DROPOFF", "confirm": True})
    assert r.status_code == 200
    body = r.json()
    assert body["accepted"] is True and body["goal_id"] == "abc123"
    assert fake_gateway.calls == [("goal", 70.0, 69.0, 1.5708, "map")]   # from config/campus_waypoints.yaml
    goal = client.get("/api/navigation/status").json()["navigation"]["dashboard_goal"]
    assert goal["waypoint"] == "C_BLOCK_DROPOFF" and goal["goal_id"] == "abc123"


def test_nav2_rejection_is_reported(make_client):
    gw = FakeGateway(goal_outcome=GoalOutcome(False, None, "Nav2 rejected the goal"))
    c = make_client(gw)
    body = c.post("/api/navigation/goal", json={"waypoint": "A_BLOCK_GATE", "confirm": True}).json()
    assert body["accepted"] is False and "rejected" in body["message"]
    assert any("not sent" in e.message for e in ctx_of(c).store.recent_events())


def test_goal_too_far_from_cart(client):
    ctx = ctx_of(client)
    ctx.store.update("tf_pose", {"x": -500.0, "y": 0.0, "yaw": 0.0, "frame": "map"})
    v = client.post("/api/navigation/goal/validate", json={"waypoint": "C_BLOCK_DROPOFF"}).json()
    assert v["valid"] is False and "more than" in v["reason"]


def test_cancel(client, fake_gateway):
    r = client.post("/api/navigation/cancel", json={})
    assert r.status_code == 200 and r.json()["success"] is True
    assert fake_gateway.calls == [("cancel",)]
