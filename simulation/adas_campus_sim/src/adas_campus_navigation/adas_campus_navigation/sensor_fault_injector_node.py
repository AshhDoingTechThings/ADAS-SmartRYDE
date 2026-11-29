"""Sensor fault injector (test tool, simulation only).

Relays the critical sensor streams from their raw simulation topics to the
topics every consumer uses, and can drop any of them on request to emulate a
cable / driver failure. Relaying is done on serialized bytes (no
deserialisation), so it adds negligible latency.

  /sim/scan_raw          -> /scan               (sensor_msgs/LaserScan)
  /sim/camera/image_raw  -> /camera/image_raw   (sensor_msgs/Image)
  /wheel/odometry_raw    -> /wheel/odometry     (nav_msgs/Odometry)
  /sim/semantic/detections_raw -> /perception/semantic_detections (vision_msgs/Detection2DArray,
                          SIMULATION-ONLY semantic camera; dropped together with the camera to emulate a
                          camera failure, or alone to emulate a perception failure)

Services (std_srvs/SetBool, data=true -> drop, false -> restore)
  /fault_injector/drop_scan   /fault_injector/drop_camera   /fault_injector/drop_odometry
  /fault_injector/drop_semantic
"""
from __future__ import annotations

import time

import rclpy
import rclpy.executors
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_srvs.srv import SetBool

STREAMS = {
    "scan": ("/sim/scan_raw", "/scan", "sensor_msgs/msg/LaserScan"),
    "camera": ("/sim/camera/image_raw", "/camera/image_raw", "sensor_msgs/msg/Image"),
    "odometry": ("/wheel/odometry_raw", "/wheel/odometry", "nav_msgs/msg/Odometry"),
    "semantic": ("/sim/semantic/detections_raw", "/perception/semantic_detections", "vision_msgs/msg/Detection2DArray"),
}


class SensorFaultInjector(Node):
    def __init__(self) -> None:
        super().__init__("sensor_fault_injector")
        # Which streams this instance relays (the launch runs the camera in its own process so that a stalled
        # large-image transport link on macOS UDP-only DDS cannot take the LiDAR down with it).
        keys = [k for k in self.declare_parameter("streams", list(STREAMS)).value if k in STREAMS]
        self.resubscribe_after = float(self.declare_parameter("resubscribe_after_s", 2.0).value)
        self.streams = {k: STREAMS[k] for k in keys}
        self.dropping = {k: False for k in self.streams}
        self.dropped_count = {k: 0 for k in self.streams}
        self.last_rx: dict[str, float] = {}
        self.resubscriptions = {k: 0 for k in self.streams}
        self.sub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pubs = {}
        self.subs = {}
        for key, (src, dst, typ) in self.streams.items():
            cls = get_message(typ)
            self.pubs[key] = self.create_publisher(cls, dst, pub_qos)
            self.subs[key] = self.create_subscription(cls, src, lambda raw, k=key: self._relay(k, raw), self.sub_qos,
                                                      raw=True)
            self.create_service(SetBool, f"/fault_injector/drop_{key}",
                                lambda req, res, k=key: self._set(k, req, res))
        # wall-clock watchdog for the simulation transport link (never for a deliberate drop)
        self.create_timer(0.5, self._watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info("[FAULT-INJECTOR] relaying " +
                               ", ".join(f"{s}->{d}" for s, d, _ in self.streams.values()))

    def _watchdog(self) -> None:
        """Recreate a subscription whose raw input fell silent although the publisher is still there.

        Works around a macOS UDP-only Fast-DDS reader stall seen under load. Consumers still see any gap
        (the safety supervisor latches SENSOR_FAULT if it exceeds its timeout), so nothing is masked.
        """
        now = time.monotonic()
        for key, (src, _dst, typ) in self.streams.items():
            last = self.last_rx.get(key)
            if last is None or now - last < self.resubscribe_after:
                continue
            if self.count_publishers(src) == 0:
                continue
            if self.resubscriptions[key] >= 1 and now - getattr(self, "_last_resub", {}).get(key, -1e9) < 10.0:
                # a fresh reader in this process did not help either: the process's DDS receive path is stuck.
                # Exit so that launch respawns the relay with a new participant (consumers still see the gap).
                self.get_logger().fatal(f"[FAULT-INJECTOR] {src} still silent after resubscribing -> restarting relay")
                raise SystemExit(3)
            self._last_resub = getattr(self, "_last_resub", {})
            self._last_resub[key] = now
            self.destroy_subscription(self.subs[key])
            self.subs[key] = self.create_subscription(get_message(typ), src, lambda raw, k=key: self._relay(k, raw),
                                                      self.sub_qos, raw=True)
            self.resubscriptions[key] += 1
            self.last_rx[key] = now
            self.get_logger().error(f"[FAULT-INJECTOR] {src} silent for {self.resubscribe_after:.1f} s with a live "
                                    f"publisher -> resubscribed (#{self.resubscriptions[key]})")

    def _relay(self, key: str, raw: bytes) -> None:
        self.last_rx[key] = time.monotonic()
        if self.dropping[key]:
            self.dropped_count[key] += 1
            return
        self.pubs[key].publish(raw)

    def _set(self, key: str, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        self.dropping[key] = bool(req.data)
        res.success = True
        res.message = f"{key} {'DROPPED' if req.data else 'restored'}"
        if req.data:
            self.get_logger().warn(f"[FAULT-INJECTOR] {res.message}")
        else:
            self.get_logger().info(f"[FAULT-INJECTOR] {res.message}")
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SensorFaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
