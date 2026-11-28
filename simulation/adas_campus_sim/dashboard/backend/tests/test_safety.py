"""Safety supervisor commands: confirmation, refusal pass-through, errors."""
from __future__ import annotations

import pytest
from conftest import FakeGateway, ctx_of

from adas_dashboard.ros_executor import TriggerOutcome


@pytest.mark.parametrize("path", ["/api/safety/arm", "/api/safety/reset-estop"])
def test_motion_enabling_commands_need_confirmation(client, fake_gateway, path):
    r = client.post(path, json={})
    assert r.status_code == 428 and r.json()["kind"] == "confirmation_required"
    assert fake_gateway.calls == []


@pytest.mark.parametrize("path,key", [("/api/safety/estop", "estop"), ("/api/safety/disarm", "disarm")])
def test_stopping_commands_never_blocked_by_confirmation(client, fake_gateway, path, key):
    r = client.post(path, json={})
    assert r.status_code == 200 and r.json()["success"] is True
    assert fake_gateway.calls == [("trigger", key)]


def test_service_names_come_from_config(client):
    services = client.get("/api/safety/status").json()["services"]
    assert services == {"arm": "/safety/arm_autonomous", "disarm": "/safety/disarm", "estop": "/safety/estop",
                        "reset_estop": "/safety/reset"}
    r = client.post("/api/safety/arm", json={"confirm": True}).json()
    assert r["service"] == "/safety/arm_autonomous"


def test_supervisor_refusal_is_returned_verbatim(make_client):
    gw = FakeGateway(trigger_outcomes={"arm": TriggerOutcome(True, False, "cannot arm from EMERGENCY_STOP")})
    c = make_client(gw)
    r = c.post("/api/safety/arm", json={"confirm": True})
    assert r.status_code == 200
    assert r.json() | {"wall_time": 0} == {"command": "arm", "service": "/safety/arm_autonomous", "called": True,
                                          "success": False, "message": "cannot arm from EMERGENCY_STOP",
                                          "wall_time": 0}
    assert any("REFUSED" in e.message for e in ctx_of(c).store.recent_events())


def test_service_unreachable_is_503(make_client):
    gw = FakeGateway(trigger_outcomes={"estop": TriggerOutcome(False, False, "service /safety/estop is not "
                                                                              "available")})
    c = make_client(gw)
    r = c.post("/api/safety/estop", json={})
    assert r.status_code == 503 and r.json()["called"] is False
    assert any(e.level == "error" for e in ctx_of(c).store.recent_events())


def test_service_timeout_reported(make_client):
    gw = FakeGateway(trigger_outcomes={"disarm": TriggerOutcome(True, False, "no response from /safety/disarm "
                                                                             "within 5 s")})
    r = make_client(gw).post("/api/safety/disarm", json={})
    assert r.status_code == 200 and r.json()["success"] is False and "no response" in r.json()["message"]


def test_unknown_body_fields_rejected(client, fake_gateway):
    assert client.post("/api/safety/estop", json={"force": True}).status_code == 422
    assert client.post("/api/safety/estop", content=b"confirm=true",
                       headers={"content-type": "application/x-www-form-urlencoded"}).status_code == 422
    assert fake_gateway.calls == []


def test_no_manual_arm_endpoint(client):
    assert client.post("/api/safety/arm-manual", json={"confirm": True}).status_code in (404, 405)
