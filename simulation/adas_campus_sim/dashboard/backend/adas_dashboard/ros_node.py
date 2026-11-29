"""The dashboard's rclpy node: typed subscriptions, TF lookups, Trigger and NavigateToPose clients.

Everything it subscribes to comes from config/dashboard_topics.yaml. It has
**no publishers** (tests/test_no_actuator_interfaces.py enforces this):
it cannot command velocity, steering, throttle, brake or joints. Callbacks
convert messages to plain Python and write them into the StateStore.
"""
from __future__ import annotations

import logging
import time
from functools import partial
from typing import Any

import numpy as np
import rclpy.time
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from . import ros_converters as conv
from .config.interfaces import InterfaceConfig, StreamSpec
from .services.image_codec import FrameTooLarge, encode_jpeg
from .state_store import StateStore, frame_key

log = logging.getLogger("adas_dashboard.ros")

NODE_NAME = "adas_dashboard_gateway"
QOS = {
    "reliable": QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
    "best_effort": QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
    "sensor": qos_profile_sensor_data,
    "transient_local": QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL),
}
STATE_EVENT_LEVEL = {"EMERGENCY_STOP": "error", "SENSOR_FAULT": "error", "PROTECTIVE_STOP": "warn"}
BEHAVIOR_EVENT_LEVEL = {"EMERGENCY_STOP": "error", "PROTECTIVE_STOP": "warn", "YIELD_AND_STOP": "warn",
                        "WAIT_FOR_CLEAR_PATH": "warn"}


class DashboardNode(Node):
    def __init__(self, cfg: InterfaceConfig, store: StateStore, **kwargs: Any) -> None:
        # use_sim_time stays false on purpose: rclpy's TimeSource would add a second Python /clock
        # subscription (~500 Hz from Gazebo). Simulation time comes from our own /clock stream instead.
        super().__init__(NODE_NAME, **kwargs)
        self.cfg = cfg
        self.store = store
        self.tcfg = cfg.telemetry
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._misc_group = MutuallyExclusiveCallbackGroup()
        self._rpc_group = ReentrantCallbackGroup()
        self._last_encode: dict[str, float] = {}
        self._last_error_event: dict[str, float] = {}
        self._prev_safety_state: str | None = None
        self._prev_behavior_state: str | None = None
        self._prev_goal: tuple[str, str] | None = None
        self._diagnostics: dict[str, dict[str, Any]] = {}
        self._last_tf_stamp: float | None = None

        for name, spec in cfg.streams.items():
            msg_cls = get_message(spec.type_name)
            group = MutuallyExclusiveCallbackGroup() if spec.kind == "image" else self._misc_group
            self.create_subscription(msg_cls, spec.topic, partial(self._dispatch, name, spec), QOS[spec.qos],
                                     callback_group=group)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        self.trigger_clients = {key: self.create_client(Trigger, s.name, callback_group=self._rpc_group)
                                for key, s in cfg.services.items()}
        nav = cfg.actions["navigate_to_pose"]
        self.nav_client = ActionClient(self, NavigateToPose, nav.name, callback_group=self._rpc_group)

        self.create_timer(0.1, self._update_pose, clock=steady, callback_group=self._misc_group)
        self.create_timer(1.0, self._update_graph, clock=steady, callback_group=self._misc_group)
        log.info("dashboard node up", extra={"streams": len(cfg.streams), "services": len(cfg.services)})

    # ------------------------------------------------------------------ dispatch
    def _dispatch(self, name: str, spec: StreamSpec, msg: Any) -> None:
        try:
            getattr(self, f"_on_{spec.kind}")(name, msg)
        except Exception as exc:  # a malformed message must never kill the executor
            now = time.monotonic()
            if now - self._last_error_event.get(name, -1e9) > 10.0:
                self._last_error_event[name] = now
                log.warning("conversion failed", extra={"stream": name, "error": repr(exc)})
                self.store.add_event("warn", "ros", f"could not convert {spec.topic}: {exc}")

    @staticmethod
    def _stamp(msg: Any) -> float | None:
        return conv.stamp_to_float(msg.header.stamp)

    # ------------------------------------------------------------------ handlers
    def _on_clock(self, name: str, msg: Any) -> None:
        t = conv.stamp_to_float(msg.clock)
        self.store.update(name, t, t)

    def _on_odometry(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.odometry(msg), self._stamp(msg))

    def _on_pose_cov(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.pose_with_covariance(msg), self._stamp(msg))

    def _on_scan(self, name: str, msg: Any) -> None:
        d = conv.scan_points(msg, self.tcfg.scan_max_points)
        pts: np.ndarray = d.pop("points")
        frame, laser_pose = d["frame"], None
        try:
            tf = self.tf_buffer.lookup_transform(self.cfg.frames.map, d["frame"], rclpy.time.Time())
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = conv.yaw_of(q)
            pts = conv.transform_points_2d(pts, t.x, t.y, yaw)
            frame = self.cfg.frames.map
            laser_pose = {"x": round(t.x, 3), "y": round(t.y, 3), "yaw": round(yaw, 4), "frame": frame}
        except TransformException:
            pass  # keep laser-frame points; the UI then only shows them in the sensor-relative views
        d.update(points=[(round(float(x), 2), round(float(y), 2)) for x, y in pts], points_frame=frame,
                 laser_pose=laser_pose)
        self.store.update(name, d, self._stamp(msg))

    def _on_image(self, name: str, msg: Any) -> None:
        stamp = self._stamp(msg)
        self.store.update(name, {"width": msg.width, "height": msg.height, "encoding": msg.encoding}, stamp)
        now = time.monotonic()
        if now - self._last_encode.get(name, -1e9) < 1.0 / self.tcfg.camera_hz:
            return
        self._last_encode[name] = now
        try:
            jpeg, w, h = encode_jpeg(conv.image_to_rgb(msg), self.tcfg.camera_max_width, self.tcfg.jpeg_quality,
                                     self.tcfg.max_jpeg_bytes)
        except FrameTooLarge as exc:
            log.warning("frame dropped", extra={"stream": name, "error": str(exc)})
            return
        self.store.update(frame_key(name), {"jpeg": jpeg, "width": w, "height": h,
                                            "topic": self.cfg.streams[name].topic}, stamp)

    def _on_detections(self, name: str, msg: Any) -> None:
        self.store.update(name, {"detections": conv.detections(msg), "frame": msg.header.frame_id},
                          self._stamp(msg))

    def _on_json_string(self, name: str, msg: Any) -> None:
        data = conv.json_string(msg)
        self.store.update(name, data, data.get("stamp") if isinstance(data.get("stamp"), (int, float)) else None)

    def _on_string(self, name: str, msg: Any) -> None:
        self.store.update(name, str(msg.data))
        if name == "safety_state" and msg.data != self._prev_safety_state:
            level = STATE_EVENT_LEVEL.get(msg.data, "info")
            if self._prev_safety_state is None:
                text = f"safety state {msg.data} (first message received)"
            else:
                text = f"safety state {self._prev_safety_state} → {msg.data}"
            self.store.add_event(level, "safety", text)  # type: ignore[arg-type]
            self._prev_safety_state = msg.data

    def _on_bool(self, name: str, msg: Any) -> None:
        self.store.update(name, bool(msg.data))

    def _on_float(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.finite(msg.data))

    def _on_imu(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.imu(msg), self._stamp(msg))

    def _on_gnss(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.gnss(msg), self._stamp(msg))

    def _on_range(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.range_reading(msg), self._stamp(msg))

    def _on_path(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.path_points(msg, self.tcfg.plan_max_points), self._stamp(msg))

    def _on_nav_feedback(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.nav_feedback(msg))

    def _on_goal_status(self, name: str, msg: Any) -> None:
        data = conv.goal_status(msg)
        self.store.update(name, data)
        latest = data["latest"]
        if latest is not None:
            key = (latest["goal_id"], latest["status"])
            if key != self._prev_goal:
                self._prev_goal = key
                level = {"aborted": "error", "canceled": "warn"}.get(latest["status"], "info")
                self.store.add_event(level, "navigation",  # type: ignore[arg-type]
                                     f"Nav2 goal {latest['goal_id'][:8]} {latest['status'].upper()}")

    def _on_behavior_state(self, name: str, msg: Any) -> None:
        data = conv.behavior_state(msg)
        self.store.update(name, data, self._stamp(msg))
        if data["state"] != self._prev_behavior_state:
            prev, self._prev_behavior_state = self._prev_behavior_state, data["state"]
            if prev is not None:
                level = BEHAVIOR_EVENT_LEVEL.get(data["state"], "info")
                tail = data["explanation"].split(" -> ")[-1] if data["explanation"] else ", ".join(data["reasons"][:1])
                self.store.add_event(level, "navigation",  # type: ignore[arg-type]
                                     f"behaviour {prev} → {data['state']}" + (f": {tail}" if tail else ""))

    def _on_local_plan(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.local_plan(msg), self._stamp(msg))

    def _on_tracked_obstacles(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.tracked_obstacles(msg), self._stamp(msg))

    def _on_route_state(self, name: str, msg: Any) -> None:
        self.store.update(name, conv.route_state(msg, self.tcfg.plan_max_points), self._stamp(msg))

    def _on_diagnostics(self, name: str, msg: Any) -> None:
        for entry in conv.diagnostics(msg):
            self._diagnostics[entry["name"]] = entry
        self.store.update(name, dict(self._diagnostics), self._stamp(msg))

    # ------------------------------------------------------------------ timers
    def _update_pose(self) -> None:
        f = self.cfg.frames
        try:
            tf = self.tf_buffer.lookup_transform(f.map, f.base, rclpy.time.Time())
        except TransformException:
            return
        stamp = conv.stamp_to_float(tf.header.stamp)
        if stamp is None or stamp == self._last_tf_stamp:
            return                                      # no new transform: let the record age (-> stale)
        self._last_tf_stamp = stamp
        t = tf.transform.translation
        self.store.update("tf_pose", {"x": round(t.x, 3), "y": round(t.y, 3),
                                      "yaw": round(conv.yaw_of(tf.transform.rotation), 4), "frame": f.map}, stamp)

    def _update_graph(self) -> None:
        names = {n for n in self.get_node_names() if n != NODE_NAME and not n.startswith("transform_listener_impl")}
        self.store.update("ros_graph", {"nodes": sorted(names)})
        self.store.update("ros_endpoints", {
            "services": {k: c.service_is_ready() for k, c in self.trigger_clients.items()},
            "navigate_to_pose": self.nav_client.server_is_ready(),
        })
