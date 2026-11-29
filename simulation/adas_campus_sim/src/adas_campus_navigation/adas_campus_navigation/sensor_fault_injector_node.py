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

import rclpy
import rclpy.executors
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
        self.dropping = {k: False for k in STREAMS}
        self.dropped_count = {k: 0 for k in STREAMS}
        sub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pubs = {}
        for key, (src, dst, typ) in STREAMS.items():
            cls = get_message(typ)
            self.pubs[key] = self.create_publisher(cls, dst, pub_qos)
            self.create_subscription(cls, src, lambda raw, k=key: self._relay(k, raw), sub_qos, raw=True)
            self.create_service(SetBool, f"/fault_injector/drop_{key}",
                                lambda req, res, k=key: self._set(k, req, res))
        self.get_logger().info("[FAULT-INJECTOR] relaying " + ", ".join(f"{s}->{d}" for s, d, _ in STREAMS.values()))

    def _relay(self, key: str, raw: bytes) -> None:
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
