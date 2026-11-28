#!/usr/bin/env python3
"""Live integration check of Mission Control against a RUNNING simulator.

    # terminal 1: simulator (headless is fine)
    ros2 launch adas_gazebo_bringup campus_sim.launch.py gui:=false rviz:=false
    # terminal 2: dashboard backend, then
    python3 dashboard/backend/integration/live_integration.py --phase live
    # stop the simulator, then
    python3 dashboard/backend/integration/live_integration.py --phase disconnected

The live phase arms the SIMULATED cart, sends a Nav2 goal, triggers the E-stop and resets it
again, exactly through the dashboard's REST API. Results are appended to
test_results/dashboard/live_integration.json. Only stdlib + websockets are used.
"""
from __future__ import annotations

import argparse
import asyncio
import io
import json
import math
import time
import urllib.error
import urllib.request
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import websockets

WS_ROOT = Path(__file__).resolve().parents[3]
BASE = "http://127.0.0.1:8765"


def http(method: str, path: str, body: dict[str, Any] | None = None) -> tuple[int, Any]:
    data = None if body is None else json.dumps(body).encode()
    # BASE is a fixed loopback http:// URL, never user input.
    req = urllib.request.Request(BASE + path, data=data, method=method,  # noqa: S310
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:  # noqa: S310
            raw = r.read()
            ctype = r.headers.get("Content-Type", "")
            return r.status, json.loads(raw) if "json" in ctype else raw
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"null")


def snapshot() -> dict[str, Any]:
    return http("GET", "/api/telemetry/snapshot")[1]


def wait_for(pred, timeout: float, period: float = 0.25) -> Any:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        v = pred()
        if v:
            return v
        time.sleep(period)
    return None


async def collect_ws(seconds: float) -> dict[str, list[dict[str, Any]]]:
    out: dict[str, list[dict[str, Any]]] = {}
    async with websockets.connect(BASE.replace("http", "ws") + "/ws/live", max_size=2**22) as ws:
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            try:
                msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=1.0))
            except TimeoutError:
                continue
            out.setdefault(msg["type"], []).append(msg)
    return out


class Report:
    def __init__(self, phase: str) -> None:
        self.phase = phase
        self.checks: list[dict[str, Any]] = []

    def check(self, n: int, name: str, passed: bool, evidence: Any) -> None:
        self.checks.append({"n": n, "name": name, "passed": bool(passed), "evidence": evidence})
        print(f"[{'PASS' if passed else 'FAIL'}] {n:>2}. {name}: {json.dumps(evidence)[:300]}")


def phase_live(rep: Report) -> None:
    code, h = http("GET", "/api/health")
    rep.check(1, "backend connects to ROS", code == 200 and h["ros"]["state"] == "connected",
              {"ros": h["ros"]["state"], "detail": h["ros"]["detail"], "gazebo": h["gazebo"]["connected"]})

    msgs = asyncio.run(collect_ws(6.0))
    tele = msgs.get("telemetry", [])
    poses = [m["vehicle"]["pose_map"] for m in tele if m["vehicle"]["pose_map"]]
    odom = next((s for s in tele[-1]["streams"] if s["name"] == "odometry"), {}) if tele else {}
    rep.check(2, "dashboard receives live vehicle telemetry", len(tele) >= 30 and len(poses) >= 30,
              {"telemetry_msgs_6s": len(tele), "with_pose": len(poses), "odometry_rate_hz": odom.get("rate_hz"),
               "last_pose": poses[-1] if poses else None})

    code, meta = http("GET", "/api/map")
    k = meta["keepout"]
    installed = WS_ROOT / "install/adas_gazebo_bringup/share/adas_gazebo_bringup/maps/provisional_map"
    same_files = all((installed / f).read_bytes() == (WS_ROOT / "maps/provisional_map" / f).read_bytes()
                     for f in ("campus_map.pgm", "campus_map.yaml", "keepout_mask.pgm", "keepout_mask.yaml"))
    code_png, png = http("GET", meta["occupancy"]["url"])
    png_ok = code_png == 200 and isinstance(png, bytes) and png[:4] == b"\x89PNG"
    try:
        import numpy as np
        from PIL import Image
        pgm = WS_ROOT / "maps/provisional_map/campus_map.pgm"
        same_pixels = bool(np.array_equal(np.array(Image.open(io.BytesIO(png))), np.array(Image.open(pgm))))
    except ImportError:
        same_pixels = None
    rep.check(3, "map renders the simulator's own map",
              meta["provisional"] and same_files and png_ok and same_pixels is not False,
              {"keepout_origin": [k["origin_x"], k["origin_y"]], "resolution": k["resolution"],
               "repo_maps_identical_to_map_server_share": same_files, "served_png_pixels_equal_pgm": same_pixels,
               "geojson_features": len(meta["geojson"]["features"]), "warning": meta["warning"]})

    scans = msgs.get("scan", [])
    seqs = [s["seq"] for s in scans]
    unique_increasing = seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    rep.check(4, "LiDAR data updates the display",
              len(scans) >= 10 and unique_increasing and all(s["frame"] == "map" and s["points"] for s in scans),
              {"scan_msgs_6s": len(scans), "points_last": len(scans[-1]["points"]) if scans else 0,
               "frame": scans[-1]["frame"] if scans else None})

    cams = msgs.get("camera", [])
    s = tele[-1]["sensors"] if tele else {}
    got_raw = any(c["stream"] == "camera" for c in cams)
    rep.check(5, "camera availability reported correctly", bool(s.get("camera_available")) == got_raw,
              {"camera_available": s.get("camera_available"),
               "annotated_available": s.get("camera_annotated_available"),
               "frames_6s": {st: sum(1 for c in cams if c["stream"] == st) for st in ("camera", "camera_annotated")},
               "frame_size": [cams[-1]["width"], cams[-1]["height"]] if cams else None})

    p = tele[-1]["perception"] if tele else {}
    rep.check(6, "YOLO shows actual detections or a truthful empty state",
              p.get("available") is not None and isinstance(p.get("detections"), list),
              {"available": p.get("available"), "model": p.get("model_name"),
               "detections": len(p.get("detections", [])), "frames_processed": p.get("frames_processed"),
               "last_inference_ms": p.get("last_inference_ms")})

    before = snapshot()["safety"]["state"]
    if before in ("EMERGENCY_STOP", "SENSOR_FAULT"):
        http("POST", "/api/safety/reset-estop", {"confirm": True})
        wait_for(lambda: snapshot()["safety"]["state"] == "DISARMED", 5)
    code, arm = http("POST", "/api/safety/arm", {"confirm": True})
    armed = wait_for(lambda: snapshot()["safety"]["state"] == "AUTONOMOUS_SIM", 5)
    rep.check(7, "safety state follows the real supervisor", code == 200 and arm["success"] and bool(armed),
              {"before": before, "arm_response": arm.get("message"), "state_after": snapshot()["safety"]["state"]})

    pose0 = snapshot()["vehicle"]["pose_map"]
    target = "MAIN_ROAD_EAST" if pose0 and pose0["x"] < 70 else "WEST_START"
    code, goal = http("POST", "/api/navigation/goal", {"waypoint": target, "confirm": True})
    fbs = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 25:
        fb = snapshot()["navigation"]["feedback"]
        # Nav2's first feedback reports 0.0 before a path exists; keep only real distances.
        if fb and fb["goal_id"] == goal.get("goal_id") and fb["distance_remaining_m"] > 0:
            fbs.append(fb["distance_remaining_m"])
            if len(fbs) > 12 and fbs[0] - fbs[-1] > 2.0:
                break
        time.sleep(0.5)
    pose1 = snapshot()["vehicle"]["pose_map"]
    moved = math.dist((pose0["x"], pose0["y"]), (pose1["x"], pose1["y"])) if pose0 and pose1 else None
    rep.check(8, "permitted Nav2 destination sent, feedback received",
              code == 200 and goal.get("accepted") and len(fbs) >= 5 and fbs[0] > fbs[-1],
              {"target": target, "goal_id": goal.get("goal_id"), "feedback_samples": len(fbs),
               "distance_remaining_first_last": [fbs[0], fbs[-1]] if fbs else None,
               "cart_moved_m": None if moved is None else round(moved, 2)})

    code, es = http("POST", "/api/safety/estop", {"confirm": True})
    stopped = wait_for(lambda: snapshot()["safety"]["state"] == "EMERGENCY_STOP", 3)
    _, rearm = http("POST", "/api/safety/arm", {"confirm": True})
    rep.check(9, "E-stop service response displayed correctly", code == 200 and es["success"] and bool(stopped)
              and rearm.get("success") is False,
              {"estop_response": es.get("message"), "state": snapshot()["safety"]["state"],
               "rearm_while_latched": rearm.get("message")})
    http("POST", "/api/navigation/cancel", {})
    http("POST", "/api/safety/reset-estop", {"confirm": True})
    wait_for(lambda: snapshot()["safety"]["state"] == "DISARMED", 5)


def phase_disconnected(rep: Report) -> None:
    ok = wait_for(lambda: (h := http("GET", "/api/health")[1])["ros"]["state"] != "connected"
                  and not h["gazebo"]["connected"], 30)
    # Every timed stream must age past its own stale_after_s (up to 6 s) before it reports STALE.
    wait_for(lambda: all(st["status"] != "ok" for st in snapshot()["streams"] if st["stale_after_s"] > 0), 20)
    s = snapshot()
    stale = sorted({st["status"] for st in s["streams"]})
    rep.check(10, "disconnecting ROS produces an explicit disconnected state",
              bool(ok) and s["vehicle"]["pose_map"] is None and s["safety"]["state"] is None and "ok" not in
              [st["status"] for st in s["streams"] if st["stale_after_s"] > 0],
              {"ros": s["ros"]["state"], "ros_detail": s["ros"]["detail"], "gazebo": s["gazebo"]["detail"],
               "stream_statuses": stale, "pose_map": s["vehicle"]["pose_map"], "safety_state": s["safety"]["state"]})


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--phase", choices=("live", "disconnected"), required=True)
    ap.add_argument("--out", default=str(WS_ROOT / "test_results/dashboard/live_integration.json"))
    args = ap.parse_args()
    rep = Report(args.phase)
    (phase_live if args.phase == "live" else phase_disconnected)(rep)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    data = json.loads(out.read_text()) if out.exists() else {"runs": []}
    data["runs"] = [r for r in data["runs"] if r["phase"] != args.phase] + [{
        "phase": args.phase, "utc": datetime.now(UTC).isoformat(timespec="seconds"),
        "passed": all(c["passed"] for c in rep.checks), "checks": rep.checks}]
    data["note"] = ("Mission Control live integration against the headless Gazebo simulation (PROVISIONAL campus). "
                    "Simulation only - says nothing about the real vehicle.")
    out.write_text(json.dumps(data, indent=2) + "\n")
    print(f"written {out.relative_to(WS_ROOT)}")
    return 0 if all(c["passed"] for c in rep.checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
