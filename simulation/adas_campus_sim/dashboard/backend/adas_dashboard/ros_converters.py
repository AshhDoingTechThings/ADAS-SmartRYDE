"""Pure ROS message -> plain-Python converters.

They use attribute access only (no rclpy import), so they are unit-testable
with real ROS messages *and* with simple stand-in objects. Values are taken
verbatim from the message; nothing is invented. Non-finite numbers become
``None`` because JSON cannot carry them and the UI must show "no data".
"""
from __future__ import annotations

import itertools
import json
import math
from typing import Any

import numpy as np

GNSS_STATUS = {-1: "NO_FIX", 0: "FIX", 1: "SBAS_FIX", 2: "GBAS_FIX"}
DIAG_LEVELS = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}
GOAL_STATUS = {0: "unknown", 1: "accepted", 2: "executing", 3: "canceling", 4: "succeeded", 5: "canceled",
               6: "aborted"}
TERMINAL_GOAL_STATUSES = {"succeeded", "canceled", "aborted"}


def finite(v: float | None, ndigits: int = 4) -> float | None:
    if v is None:
        return None
    f = float(v)
    return round(f, ndigits) if math.isfinite(f) else None


def stamp_to_float(stamp: Any) -> float | None:
    """builtin_interfaces/Time -> seconds; 0 means "unset" and returns None."""
    if stamp is None:
        return None
    t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    return round(t, 3) if t > 0 else None


def duration_to_float(d: Any) -> float:
    return round(float(d.sec) + float(d.nanosec) * 1e-9, 3)


def quaternion_to_rpy(q: Any) -> tuple[float, float, float]:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def yaw_of(q: Any) -> float:
    return quaternion_to_rpy(q)[2]


def uuid_hex(goal_id: Any) -> str:
    return bytes(bytearray(goal_id.uuid)).hex()


# ---------------------------------------------------------------------- converters
def odometry(msg: Any) -> dict[str, Any]:
    p = msg.pose.pose
    return {
        "x": finite(p.position.x), "y": finite(p.position.y), "yaw": finite(yaw_of(p.orientation)),
        "v": finite(msg.twist.twist.linear.x), "omega": finite(msg.twist.twist.angular.z),
        "frame": msg.header.frame_id, "child_frame": msg.child_frame_id,
    }


def pose_with_covariance(msg: Any) -> dict[str, Any]:
    p = msg.pose.pose
    c = list(msg.pose.covariance)
    return {
        "x": finite(p.position.x), "y": finite(p.position.y), "yaw": finite(yaw_of(p.orientation)),
        "std_xy": finite(math.sqrt(max(c[0], c[7], 0.0))), "std_yaw": finite(math.sqrt(max(c[35], 0.0))),
        "frame": msg.header.frame_id,
    }


def scan_points(msg: Any, max_points: int) -> dict[str, Any]:
    """Valid returns as (x, y) in the laser frame, decimated to at most ``max_points``."""
    r = np.asarray(msg.ranges, dtype=float)
    n = r.size
    ang = msg.angle_min + np.arange(n) * msg.angle_increment
    valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
    rv, av = r[valid], ang[valid]
    if rv.size > max_points:
        idx = np.linspace(0, rv.size - 1, max_points).astype(int)
        rv, av = rv[idx], av[idx]
    pts = np.stack([rv * np.cos(av), rv * np.sin(av)], axis=1) if rv.size else np.zeros((0, 2))
    return {
        "frame": msg.header.frame_id, "n_beams": int(n), "n_valid": int(valid.sum()),
        "min_range": finite(float(r[valid].min())) if valid.any() else None,
        "angle_min": finite(msg.angle_min), "angle_max": finite(msg.angle_max),
        "range_max": finite(msg.range_max), "points": pts,
    }


def transform_points_2d(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    if points.size == 0:
        return points
    c, s = math.cos(yaw), math.sin(yaw)
    out = np.empty_like(points)
    out[:, 0] = x + c * points[:, 0] - s * points[:, 1]
    out[:, 1] = y + s * points[:, 0] + c * points[:, 1]
    return out


def image_to_rgb(msg: Any) -> np.ndarray:
    """rgb8/bgr8/rgba8/bgra8/mono8 sensor_msgs/Image -> HxWx3 uint8 RGB array."""
    enc = msg.encoding.lower()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(f"unsupported image encoding {msg.encoding!r}")
    if msg.height * msg.step > len(msg.data) or msg.step < msg.width * channels:
        raise ValueError("image buffer smaller than height*step")
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    img = buf[: msg.height * msg.step].reshape(msg.height, msg.step)[:, : msg.width * channels]
    img = img.reshape(msg.height, msg.width, channels)
    if enc == "bgr8":
        img = img[:, :, ::-1]
    elif enc == "rgba8":
        img = img[:, :, :3]
    elif enc == "bgra8":
        img = img[:, :, 2::-1]
    elif enc == "mono8":
        img = np.repeat(img, 3, axis=2)
    return np.ascontiguousarray(img)


def detections(msg: Any) -> list[dict[str, Any]]:
    out = []
    for d in msg.detections:
        best = max(d.results, key=lambda h: h.hypothesis.score, default=None)
        out.append({
            "class_name": str(best.hypothesis.class_id) if best else "",
            "score": finite(best.hypothesis.score, 3) if best else 0.0,
            "cx": finite(d.bbox.center.position.x, 1), "cy": finite(d.bbox.center.position.y, 1),
            "width": finite(d.bbox.size_x, 1), "height": finite(d.bbox.size_y, 1),
        })
    return out


def json_string(msg: Any) -> dict[str, Any]:
    try:
        data = json.loads(msg.data)
    except (TypeError, ValueError) as exc:
        return {"_parse_error": str(exc)}
    return data if isinstance(data, dict) else {"_parse_error": "payload is not a JSON object"}


def imu(msg: Any) -> dict[str, Any]:
    roll, pitch, yaw = quaternion_to_rpy(msg.orientation)
    a = msg.linear_acceleration
    return {"roll": finite(roll), "pitch": finite(pitch), "yaw": finite(yaw),
            "angular_velocity_z": finite(msg.angular_velocity.z),
            "linear_acceleration": (finite(a.x, 3), finite(a.y, 3), finite(a.z, 3)), "frame": msg.header.frame_id}


def gnss(msg: Any) -> dict[str, Any]:
    cov = list(msg.position_covariance)
    std = math.sqrt(max(cov[0], cov[4])) if msg.position_covariance_type > 0 and len(cov) >= 5 else None
    return {"latitude": finite(msg.latitude, 8), "longitude": finite(msg.longitude, 8),
            "altitude": finite(msg.altitude, 3), "status": int(msg.status.status),
            "status_text": GNSS_STATUS.get(int(msg.status.status), "UNKNOWN"),
            "horizontal_std_m": finite(std, 3), "frame": msg.header.frame_id}


def range_reading(msg: Any) -> dict[str, Any]:
    r = float(msg.range)
    return {"range_m": finite(r, 3), "no_echo": not math.isfinite(r), "min_range_m": finite(msg.min_range, 3),
            "max_range_m": finite(msg.max_range, 3), "frame": msg.header.frame_id}


def path_points(msg: Any, max_points: int) -> dict[str, Any]:
    pts = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
    length = sum(math.dist(a, b) for a, b in itertools.pairwise(pts))
    if len(pts) > max_points:
        idx = np.linspace(0, len(pts) - 1, max_points).astype(int)
        pts = [pts[i] for i in idx]
    return {"frame": msg.header.frame_id, "points": [(round(x, 2), round(y, 2)) for x, y in pts],
            "length_m": round(length, 2)}


def nav_feedback(msg: Any) -> dict[str, Any]:
    fb = msg.feedback
    cp = fb.current_pose
    return {
        "goal_id": uuid_hex(msg.goal_id),
        "distance_remaining_m": finite(fb.distance_remaining, 2) or 0.0,
        "eta_s": duration_to_float(fb.estimated_time_remaining),
        "navigation_time_s": duration_to_float(fb.navigation_time),
        "recoveries": int(fb.number_of_recoveries),
        "current_pose": {"x": finite(cp.pose.position.x), "y": finite(cp.pose.position.y),
                         "yaw": finite(yaw_of(cp.pose.orientation)), "frame": cp.header.frame_id,
                         "stamp": stamp_to_float(cp.header.stamp)},
    }


def goal_status(msg: Any) -> dict[str, Any]:
    """Latest goal (by acceptance stamp) of an action_msgs/GoalStatusArray."""
    goals = [{"goal_id": uuid_hex(s.goal_info.goal_id), "status": GOAL_STATUS.get(int(s.status), "unknown"),
              "accepted": stamp_to_float(s.goal_info.stamp) or 0.0} for s in msg.status_list]
    goals.sort(key=lambda g: float(g["accepted"]))  # type: ignore[arg-type]
    return {"goals": goals, "latest": goals[-1] if goals else None}


def diagnostics(msg: Any) -> list[dict[str, Any]]:
    out = []
    for s in msg.status:
        lvl = s.level if isinstance(s.level, int) else int.from_bytes(bytes(s.level), "little")
        out.append({"name": s.name, "level": DIAG_LEVELS.get(lvl, "ERROR"), "message": s.message,
                    "hardware_id": s.hardware_id})
    return out


# ---------------------------------------------------------------------- behaviour layer (adas_interfaces)
def _xy(points: Any, step: int = 1) -> list[tuple[float, float]]:
    out = []
    for p in list(points)[::max(step, 1)]:
        x, y = finite(p.x, 2), finite(p.y, 2)
        if x is not None and y is not None:
            out.append((x, y))
    return out


def _decimate(pts: list[tuple[float, float]], max_points: int) -> list[tuple[float, float]]:
    if len(pts) <= max_points:
        return pts
    idx = np.linspace(0, len(pts) - 1, max_points).astype(int)
    return [pts[i] for i in idx]


def behavior_state(msg: Any) -> dict[str, Any]:
    """adas_interfaces/BehaviorState -> dict (verbatim; non-finite -> None)."""
    return {
        "state": str(msg.state), "previous_state": str(msg.previous_state),
        "time_in_state_s": finite(msg.time_in_state, 2), "decision": str(msg.decision),
        "bypass_side": str(msg.bypass_side), "speed_cap_mps": finite(msg.speed_cap, 3),
        "primary_obstacle_id": int(msg.primary_obstacle_id) or None,
        "primary_obstacle_class": str(msg.primary_obstacle_class) or None,
        "primary_obstacle_distance_m": (finite(msg.primary_obstacle_distance, 2)
                                        if int(msg.primary_obstacle_id) else None),
        "obstacle_in_route": bool(msg.obstacle_in_route), "explanation": str(msg.explanation),
        "reasons": [str(r) for r in msg.reasons], "left_bypass_status": str(msg.left_bypass_status),
        "right_bypass_status": str(msg.right_bypass_status),
        "checklist": [{"number": int(c.number), "name": str(c.name), "passed": bool(c.passed), "detail": str(c.detail)}
                      for c in msg.checklist],
        "rejoin_status": str(msg.rejoin_status), "supervisor_state": str(msg.supervisor_state),
        "distance_to_goal_m": finite(msg.distance_to_goal, 1),
        "counters": {"bypasses_started": int(msg.bypasses_started), "bypasses_completed": int(msg.bypasses_completed),
                     "bypasses_aborted": int(msg.bypasses_aborted), "bypasses_rejected": int(msg.bypasses_rejected)},
    }


def local_plan(msg: Any, max_points: int = 120) -> dict[str, Any]:
    cands = []
    for i, c in enumerate(msg.candidates):
        cands.append({"name": str(c.name), "valid": bool(c.valid), "selected": i == int(msg.selected_index),
                      "points": _decimate(_xy(c.path), max_points),
                      "reasons": [str(r) for r in c.rejection_reasons][:4],
                      "cost": finite(c.cost, 3) if bool(c.valid) else None,
                      "min_person_clearance_m": finite(c.min_person_clearance, 2)
                      if float(c.min_person_clearance) >= 0 else None})
    return {"frame": str(msg.header.frame_id), "candidates": cands, "selected": str(msg.selected_name) or None,
            "nav2_plan_validated": bool(msg.nav2_plan_validated),
            "nav2_plan_violations": [str(v) for v in msg.nav2_plan_violations][:4]}


def tracked_obstacles(msg: Any) -> dict[str, Any]:
    obs = []
    for o in msg.obstacles:
        pred = None
        if len(o.predicted_positions) and len(o.predicted_radii):
            last = o.predicted_positions[-1]
            pred = (finite(last.x, 2), finite(last.y, 2), finite(o.predicted_radii[-1], 2))
            if None in pred:
                pred = None
        obs.append({"id": int(o.id), "semantic_class": str(o.semantic_class), "class_source": str(o.class_source),
                    "class_confidence": finite(o.class_confidence, 2), "person_possible": bool(o.person_possible),
                    "camera_confirmed": bool(o.camera_confirmed), "sensor_conflict": bool(o.sensor_conflict),
                    "conflict_reason": str(o.conflict_reason), "x": finite(o.position.x, 2) or 0.0,
                    "y": finite(o.position.y, 2) or 0.0, "radius": finite(o.radius, 2) or 0.0,
                    "distance_m": finite(o.distance, 2), "speed_mps": finite(o.speed, 2), "motion": str(o.motion),
                    "tracking_confidence": finite(o.tracking_confidence, 2), "predicted": pred})
    return {"frame": str(msg.header.frame_id), "obstacles": obs,
            "health": {"lidar_ok": bool(msg.lidar_ok), "camera_ok": bool(msg.camera_ok),
                       "localization_ok": bool(msg.localization_ok), "calibration_valid": bool(msg.calibration_valid),
                       "calibration_status": str(msg.calibration_status),
                       "camera_sources": [str(s) for s in msg.camera_sources]}}


def route_state(msg: Any, max_points: int = 400) -> dict[str, Any]:
    return {
        "has_route": bool(msg.has_route), "destination_id": int(msg.destination_id),
        "route_version": int(msg.route_version), "replan_count": int(msg.replan_count),
        "progress": finite(msg.progress, 3), "distance_remaining_m": finite(msg.distance_remaining, 1),
        "deviation_from_original_m": finite(msg.deviation_from_original, 2),
        "destination_preserved": bool(msg.destination_preserved), "navigation_status": str(msg.navigation_status),
        "geometry_status": str(msg.geometry_status), "route_length_m": finite(msg.route_length, 1),
        "original_route": _decimate(_xy([p.pose.position for p in msg.original_route.poses]), max_points),
    }
