"""Health, capabilities, map and the security guards."""
from __future__ import annotations

from conftest import ctx_of


def test_health_reports_simulation_only(client):
    r = client.get("/api/health")
    assert r.status_code == 200
    body = r.json()
    assert body["status"] == "ok"
    assert body["simulation_only"] is True
    assert body["hardware_outputs_enabled"] is False
    assert body["ros"]["state"] == "starting"           # gateway up, no graph scan yet
    assert body["gazebo"]["connected"] is False


def test_capabilities_list_only_subscriptions_services_and_one_action(client):
    caps = client.get("/api/capabilities").json()
    directions = {e["direction"] for e in caps["interfaces"]}
    assert directions == {"subscribe", "service_call", "action_client"}
    services = {e["name"] for e in caps["interfaces"] if e["direction"] == "service_call"}
    assert services == {"/safety/arm_autonomous", "/safety/disarm", "/safety/estop", "/safety/reset"}
    actions = [e["name"] for e in caps["interfaces"] if e["direction"] == "action_client"]
    assert actions == ["/navigate_to_pose"]
    assert caps["notice"] == "SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED"
    assert caps["replay_reports"] >= 12


def test_map_metadata_comes_from_project_files(client):
    m = client.get("/api/map").json()
    assert m["provisional"] is True
    assert m["warning"] == "PROVISIONAL MAP — NOT A SURVEYED VJIT CAMPUS MAP"
    assert m["frame"] == "map"
    # values from maps/provisional_map/*.yaml, not hard-coded in the dashboard
    assert m["occupancy"]["resolution"] == 0.1 and m["keepout"]["resolution"] == 0.2
    assert (m["keepout"]["origin_x"], m["keepout"]["origin_y"]) == (-19.2, -45.2)
    names = {w["name"] for w in m["waypoints"]}
    assert {"A_BLOCK_GATE", "C_BLOCK_DROPOFF", "WEST_START"} <= names
    assert all(w["drivable"] for w in m["waypoints"])
    assert m["geojson"]["properties"]["verified"] is False
    assert m["vehicle"]["provisional"] is True


def test_map_layers_are_png(client):
    for layer in ("occupancy", "keepout"):
        r = client.get(f"/api/map/layers/{layer}.png")
        assert r.status_code == 200 and r.content[:8] == b"\x89PNG\r\n\x1a\n"
    assert client.get("/api/map/layers/secret.png").status_code == 422


def test_rejects_foreign_host_header(client):
    r = client.get("/api/health", headers={"host": "attacker.example"})
    assert r.status_code == 400


def test_rejects_cross_origin_post(client, fake_gateway):
    r = client.post("/api/safety/disarm", json={}, headers={"origin": "http://attacker.example"})
    assert r.status_code == 403
    assert fake_gateway.calls == []


def test_allows_dev_server_origin(client):
    r = client.post("/api/safety/disarm", json={}, headers={"origin": "http://127.0.0.1:5173"})
    assert r.status_code == 200


def test_spa_fallback_reports_missing_build_and_never_shadows_api(client):
    assert client.get("/api/does-not-exist").status_code == 404
    r = client.get("/")
    assert r.status_code == 404 and "frontend not built" in r.json()["detail"]


def test_serves_built_frontend(make_client, fake_gateway, tmp_path):
    dist = tmp_path / "dist"
    (dist / "assets").mkdir(parents=True)
    (dist / "index.html").write_text("<!doctype html><title>Mission Control</title>")
    (dist / "assets" / "app.js").write_text("console.log(1)")
    c = make_client(fake_gateway, frontend_dist=dist)
    assert "Mission Control" in c.get("/").text
    assert "Mission Control" in c.get("/navigation").text          # SPA route
    assert c.get("/assets/app.js").status_code == 200
    assert c.get("/../../etc/passwd").status_code in (200, 404)     # never escapes dist
    assert "root:" not in c.get("/../../etc/passwd").text
    assert ctx_of(c).frontend_served
