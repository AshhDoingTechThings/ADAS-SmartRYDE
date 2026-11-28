"""Keyboard teleop for MANUAL_SIM mode (simulation only).

Run in its own terminal:  ros2 run adas_vehicle_control keyboard_teleop
Then arm manual mode:     ros2 service call /safety/arm_manual std_srvs/srv/Trigger

Keys: w/s speed +/-0.1 m/s, a/d steer +/-5 deg, x centre steering,
      space stop (speed 0), e E-STOP, q quit.
Publishes ackermann_msgs/AckermannDriveStamped on /manual/ackermann_cmd at 10 Hz.
The safety supervisor still applies all limits and stop zones.
"""
from __future__ import annotations

import math
import select
import sys
import termios
import tty

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from std_msgs.msg import Bool


class KeyboardTeleop(Node):
    def __init__(self) -> None:
        super().__init__("keyboard_teleop")
        self.speed = 0.0
        self.steer = 0.0
        self.pub = self.create_publisher(AckermannDriveStamped, "/manual/ackermann_cmd", 10)
        self.estop = self.create_publisher(Bool, "/safety/estop_button", 10)
        self.create_timer(0.1, self._publish)

    def _publish(self) -> None:
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.drive.speed = self.speed
        m.drive.steering_angle = self.steer
        self.pub.publish(m)

    def key(self, c: str) -> bool:
        if c == "w":
            self.speed = round(min(self.speed + 0.1, 3.0), 2)
        elif c == "s":
            self.speed = round(max(self.speed - 0.1, 0.0), 2)
        elif c == "a":
            self.steer = min(self.steer + math.radians(5), math.radians(30))
        elif c == "d":
            self.steer = max(self.steer - math.radians(5), -math.radians(30))
        elif c == "x":
            self.steer = 0.0
        elif c == " ":
            self.speed = 0.0
        elif c == "e":
            self.speed = 0.0
            self.estop.publish(Bool(data=True))
        elif c == "q":
            return False
        print(f"\rspeed={self.speed:4.2f} m/s steer={math.degrees(self.steer):6.1f} deg   ", end="", flush=True)
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyboardTeleop()
    if not sys.stdin.isatty():
        node.get_logger().error("keyboard_teleop needs an interactive terminal")
        return
    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        running = True
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                running = node.key(sys.stdin.read(1))
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.speed = 0.0
        node._publish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
