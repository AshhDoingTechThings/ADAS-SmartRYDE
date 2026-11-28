"""Simulated drive-by-wire interface: steering, throttle and brake (SIMULATION ONLY).

Takes the *gated* command from the safety supervisor and drives the Gazebo
joints through ros_gz_bridge. It never touches real hardware: the only
outputs are std_msgs/Float64 topics that the bridge forwards to Gazebo.

Inputs
  /vehicle/ackermann_cmd   ackermann_msgs/AckermannDriveStamped (from supervisor)
  /safety/stop_active      std_msgs/Bool
  /joint_states            sensor_msgs/JointState (steering feedback)
Outputs (to Gazebo)
  /model/<name>/front_{left,right}_steer/cmd_pos   std_msgs/Float64  [rad]
  /model/<name>/rear_{left,right}_wheel/cmd_vel    std_msgs/Float64  [rad/s]
Outputs (feedback / telemetry)
  /vehicle/steering_angle      std_msgs/Float32  measured bicycle-equivalent angle [rad]
  /vehicle/steering_command    std_msgs/Float32  rate-limited commanded angle [rad]
  /vehicle/throttle_position   std_msgs/Float32  0..1 (simulated actuator)
  /vehicle/brake_position      std_msgs/Float32  0..1 (simulated actuator)
  /vehicle/speed_command       std_msgs/Float32  rate-limited speed [m/s]

Defence in depth: if no gated command arrives for ``command_watchdog_s`` the
interface itself brakes to a stop, independent of the supervisor.
"""
from __future__ import annotations

import math

import rclpy
import rclpy.executors
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64

from .config_utils import HARDWARE_OUTPUT_ENABLED, effective_max_speed, load_vehicle
from .kinematics import (LongitudinalConfig, LongitudinalState, ackermann_wheel_angles,
                         bicycle_angle_from_wheels, longitudinal_step, rate_limit, rear_wheel_speeds)


class VehicleInterfaceSim(Node):
    def __init__(self) -> None:
        super().__init__("vehicle_interface_sim")
        if HARDWARE_OUTPUT_ENABLED:  # pragma: no cover - guard
            raise RuntimeError("hardware output must never be enabled in the simulation package")
        if bool(self.declare_parameter("hardware_output", False).value):
            raise RuntimeError("hardware_output=true is not supported: this node is simulation-only")
        v = load_vehicle(str(self.declare_parameter("vehicle_config_file", "").value))
        self.model = str(v["name"])
        self.L = float(v["wheelbase"])
        self.track_f = float(v["track_front"])
        self.track_r = float(v["track_rear"])
        self.r_wheel = float(v["wheel_radius"])
        self.max_steer = float(v["max_steering_angle"])
        self.max_steer_rate = float(v["max_steering_rate"])
        self.lcfg = LongitudinalConfig(
            max_speed=effective_max_speed(v, float(self.declare_parameter("max_speed", 0.0).value)),
            hard_max_speed=float(v["hard_max_speed"]),
            allow_reverse=bool(v["allow_reverse"]), max_acceleration=float(v["max_acceleration"]),
            max_deceleration=float(v["max_deceleration"]), brake_deceleration=float(v["brake_deceleration"]),
            actuator_time_constant=float(v["actuator_time_constant"]))
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        self.watchdog_s = float(self.declare_parameter("command_watchdog_s", 0.3).value)

        self.long = LongitudinalState()
        self.steer_cmd = 0.0
        self.target_speed = 0.0
        self.target_steer = 0.0
        self.stop_active = True
        self.last_cmd_time: float | None = None
        self.last_tick: float | None = None
        self.steer_meas = 0.0

        self.create_subscription(AckermannDriveStamped, "/vehicle/ackermann_cmd", self._on_cmd, 10)
        self.create_subscription(Bool, "/safety/stop_active", self._on_stop, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        base = f"/model/{self.model}"
        self.pub_fl = self.create_publisher(Float64, f"{base}/front_left_steer/cmd_pos", 10)
        self.pub_fr = self.create_publisher(Float64, f"{base}/front_right_steer/cmd_pos", 10)
        self.pub_rl = self.create_publisher(Float64, f"{base}/rear_left_wheel/cmd_vel", 10)
        self.pub_rr = self.create_publisher(Float64, f"{base}/rear_right_wheel/cmd_vel", 10)
        self.pub_steer_meas = self.create_publisher(Float32, "/vehicle/steering_angle", 10)
        self.pub_steer_cmd = self.create_publisher(Float32, "/vehicle/steering_command", 10)
        self.pub_throttle = self.create_publisher(Float32, "/vehicle/throttle_position", 10)
        self.pub_brake = self.create_publisher(Float32, "/vehicle/brake_position", 10)
        self.pub_speed = self.create_publisher(Float32, "/vehicle/speed_command", 10)
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.get_logger().info(f"[VEHICLE-SIM] simulated steering/throttle/brake for '{self.model}' "
                               f"(Gazebo joints only, hardware output DISABLED)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: AckermannDriveStamped) -> None:
        self.target_speed = msg.drive.speed
        self.target_steer = max(-self.max_steer, min(self.max_steer, msg.drive.steering_angle))
        self.last_cmd_time = self._now()

    def _on_stop(self, msg: Bool) -> None:
        self.stop_active = bool(msg.data)

    def _on_joints(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if "front_left_steer_joint" in pos and "front_right_steer_joint" in pos:
            self.steer_meas = bicycle_angle_from_wheels(pos["front_left_steer_joint"], pos["front_right_steer_joint"])

    def _tick(self) -> None:
        now = self._now()
        dt = 1.0 / self.rate_hz if self.last_tick is None else max(0.0, min(0.1, now - self.last_tick))
        self.last_tick = now
        if dt == 0.0:
            return
        watchdog = self.last_cmd_time is None or now - self.last_cmd_time > self.watchdog_s
        stop = self.stop_active or watchdog
        self.long = longitudinal_step(self.long, self.target_speed, stop, dt, self.lcfg)
        self.steer_cmd = rate_limit(self.steer_cmd, self.target_steer, self.max_steer_rate, dt)

        left, right = ackermann_wheel_angles(self.steer_cmd, self.L, self.track_f)
        v_l, v_r = rear_wheel_speeds(self.long.speed_cmd, self.steer_cmd, self.L, self.track_r)
        self.pub_fl.publish(Float64(data=left))
        self.pub_fr.publish(Float64(data=right))
        self.pub_rl.publish(Float64(data=v_l / self.r_wheel))
        self.pub_rr.publish(Float64(data=v_r / self.r_wheel))
        self.pub_steer_meas.publish(Float32(data=float(self.steer_meas)))
        self.pub_steer_cmd.publish(Float32(data=float(self.steer_cmd)))
        self.pub_throttle.publish(Float32(data=float(self.long.throttle)))
        self.pub_brake.publish(Float32(data=float(self.long.brake)))
        self.pub_speed.publish(Float32(data=float(self.long.speed_cmd)))

    def stop_outputs(self) -> None:
        """Command zero wheel speed on shutdown (simulated joints)."""
        for pub in (self.pub_rl, self.pub_rr):
            pub.publish(Float64(data=0.0))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VehicleInterfaceSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_outputs()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
