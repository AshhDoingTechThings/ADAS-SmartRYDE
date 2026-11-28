"""Convert the narrow-cone gpu_lidar stand-ins into sensor_msgs/Range.

Gazebo Harmonic has no dedicated sonar sensor, so each A02YYUW ultrasonic is
modelled as a small multi-ray lidar covering the (placeholder) beam cone.
The Range reported is the minimum valid ray, i.e. the nearest echo, which is
how a single-echo ultrasonic behaves. Per REP-117, +inf means "no echo".

sub /sim/ultrasonic/<name>  sensor_msgs/LaserScan
pub /ultrasonic/<name>      sensor_msgs/Range (radiation_type = ULTRASOUND)
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
import rclpy.executors
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


def nearest_echo(ranges, range_min: float, range_max: float) -> float:
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return float(r[ok].min()) if ok.any() else math.inf


class UltrasonicRangeConverter(Node):
    def __init__(self) -> None:
        super().__init__("ultrasonic_range_converter")
        cfg_file = str(self.declare_parameter("sensor_config_file", "").value)
        with open(cfg_file) as fh:
            us = yaml.safe_load(fh)["ultrasonic"]
        self.fov = float(us["field_of_view_rad"])
        self.rmin = float(us["range_min"])
        self.rmax = float(us["range_max"])
        self.pubs = {}
        for s in us["sensors"]:
            name = s["name"]
            self.pubs[name] = self.create_publisher(Range, f"/ultrasonic/{name}", qos_profile_sensor_data)
            self.create_subscription(LaserScan, f"/sim/ultrasonic/{name}",
                                     lambda msg, n=name: self._on_scan(n, msg), qos_profile_sensor_data)
        self.get_logger().info(f"[ULTRASONIC] converting {list(self.pubs)} -> sensor_msgs/Range")

    def _on_scan(self, name: str, msg: LaserScan) -> None:
        out = Range()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = name
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.fov
        out.min_range = self.rmin
        out.max_range = self.rmax
        out.range = nearest_echo(msg.ranges, max(msg.range_min, self.rmin), min(msg.range_max, self.rmax))
        self.pubs[name].publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UltrasonicRangeConverter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
