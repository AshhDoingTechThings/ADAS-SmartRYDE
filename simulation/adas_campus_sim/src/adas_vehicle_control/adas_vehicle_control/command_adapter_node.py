"""Nav2 velocity command -> Ackermann drive request.

Command contract (documented in docs/TOPICS_AND_TF.md):
  Nav2 controller_server --(geometry_msgs/Twist /nav/cmd_vel)--> this node
  this node --(ackermann_msgs/AckermannDriveStamped /vehicle/ackermann_cmd_request)--> safety supervisor
  safety supervisor --(/vehicle/ackermann_cmd)--> vehicle_interface_sim --> Gazebo joints

steering = atan(wheelbase * omega / v), clamped to the configured limit;
a pure rotation request (v ~ 0, omega != 0) cannot be executed by a car and
holds the previous steering angle with zero speed.
"""
from __future__ import annotations

import rclpy
import rclpy.executors
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
from rclpy.node import Node

from .config_utils import effective_max_speed, load_vehicle
from .kinematics import twist_to_ackermann


class CommandAdapter(Node):
    def __init__(self) -> None:
        super().__init__("ackermann_command_adapter")
        v = load_vehicle(str(self.declare_parameter("vehicle_config_file", "").value))
        self.wheelbase = float(v["wheelbase"])
        self.max_steer = float(v["max_steering_angle"])
        # max_speed parameter (from the launch argument) > 0 overrides vehicle_dimensions.yaml
        self.max_speed = effective_max_speed(v, float(self.declare_parameter("max_speed", 0.0).value))
        self.allow_reverse = bool(v["allow_reverse"])
        self.last_steer = 0.0
        self.pub = self.create_publisher(AckermannDriveStamped, "/vehicle/ackermann_cmd_request", 10)
        self.create_subscription(Twist, "/nav/cmd_vel", self._on_twist, 10)
        self.get_logger().info(f"[ADAPTER] /nav/cmd_vel -> /vehicle/ackermann_cmd_request "
                               f"(L={self.wheelbase} m, max_steer={self.max_steer:.3f} rad, vmax={self.max_speed})")

    def _on_twist(self, msg: Twist) -> None:
        v = msg.linear.x
        if not self.allow_reverse:
            v = max(0.0, v)
        v = max(-self.max_speed, min(self.max_speed, v))
        speed, steer = twist_to_ackermann(v, msg.angular.z, self.wheelbase, self.max_steer, self.last_steer)
        self.last_steer = steer
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        out.drive.speed = float(speed)
        out.drive.steering_angle = float(steer)
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CommandAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
