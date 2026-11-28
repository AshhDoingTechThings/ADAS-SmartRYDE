"""Wheel-encoder odometry for the simulated Ackermann cart.

Simulates what the real cart's rear-wheel encoders + steering encoder would
provide: speed from the two rear wheel velocities (with configurable
quantisation/noise), steering from the knuckle angles, and dead-reckoned pose
by exact bicycle-arc integration. Publishes nav_msgs/Odometry on
``/wheel/odometry_raw`` (frame odom -> base_footprint). It does NOT publish TF;
robot_localization's EKF owns odom->base_footprint.

The sensor_fault_injector relays /wheel/odometry_raw -> /wheel/odometry so
that scenario tests can make the odometry stream go stale.
"""
from __future__ import annotations

import math
import random

import rclpy
import rclpy.executors
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .config_utils import load_vehicle
from .kinematics import Pose2D, bicycle_angle_from_wheels, integrate_bicycle


class WheelOdometry(Node):
    def __init__(self) -> None:
        super().__init__("wheel_odometry")
        v = load_vehicle(str(self.declare_parameter("vehicle_config_file", "").value))
        sensor_file = str(self.declare_parameter("sensor_config_file", "").value)
        self.L = float(v["wheelbase"])
        self.r = float(v["wheel_radius"])
        enc = {"ticks_per_revolution": 1024, "velocity_noise_stddev": 0.01, "publish_rate_hz": 50.0}
        if sensor_file:
            with open(sensor_file) as fh:
                enc.update(yaml.safe_load(fh).get("wheel_encoders", {}))
        self.ticks = int(enc["ticks_per_revolution"])
        self.noise = float(enc["velocity_noise_stddev"])
        self.min_period = 1.0 / float(enc["publish_rate_hz"])
        self.rng = random.Random(int(self.declare_parameter("seed", 7).value))
        self.pose = Pose2D()
        self.last_stamp: float | None = None
        self.last_pub: float = -1e9
        self.pub = self.create_publisher(Odometry, "/wheel/odometry_raw", 20)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 50)
        self.get_logger().info("[ODOM] wheel-encoder odometry -> /wheel/odometry_raw (no TF)")

    def _ticks(self, angle: float) -> int:
        """Encoder count for a wheel angle (what a quadrature counter would hold)."""
        return math.floor(angle / (2.0 * math.pi / self.ticks))

    def _on_joints(self, msg: JointState) -> None:
        """Sample the simulated encoders at the encoder publish rate.

        Like a real encoder interface, speed = (tick delta x tick angle) / sample
        period, computed from accumulated *position* counts - not from the
        instantaneous joint velocity - plus a little Gaussian noise.
        """
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        pos = dict(zip(msg.name, msg.position))
        needed = ("rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_steer_joint", "front_right_steer_joint")
        if not all(n in pos for n in needed):
            return
        ticks = (self._ticks(pos["rear_left_wheel_joint"]), self._ticks(pos["rear_right_wheel_joint"]))
        if self.last_stamp is None:
            self.last_stamp, self.last_ticks = stamp, ticks
            return
        dt = stamp - self.last_stamp
        if dt < self.min_period:
            return
        tick_rad = 2.0 * math.pi / self.ticks
        wl = (ticks[0] - self.last_ticks[0]) * tick_rad / dt + self.rng.gauss(0.0, self.noise)
        wr = (ticks[1] - self.last_ticks[1]) * tick_rad / dt + self.rng.gauss(0.0, self.noise)
        self.last_stamp, self.last_ticks = stamp, ticks
        v = self.r * (wl + wr) / 2.0
        steer = bicycle_angle_from_wheels(pos["front_left_steer_joint"], pos["front_right_steer_joint"])
        self.pose, yaw_rate = integrate_bicycle(self.pose, v, steer, self.L, dt)
        self.last_pub = stamp
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = self.pose.x
        odom.pose.pose.position.y = self.pose.y
        odom.pose.pose.orientation.z = math.sin(self.pose.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.pose.yaw / 2.0)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = yaw_rate
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.05
        pc[14] = pc[21] = pc[28] = 1e6
        pc[35] = 0.1
        odom.pose.covariance = pc
        tc = [0.0] * 36
        tc[0] = 0.01
        tc[7] = 0.001          # non-holonomic: lateral velocity is ~0
        tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.02
        odom.twist.covariance = tc
        self.pub.publish(odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
