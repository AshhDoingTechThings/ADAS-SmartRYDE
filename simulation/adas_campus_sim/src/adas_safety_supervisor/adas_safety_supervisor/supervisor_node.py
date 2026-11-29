"""ROS 2 node wrapping the simulation-only safety supervisor.

Sits between the drive-request producers (Nav2 adapter / manual teleop) and
the simulated vehicle interface. It is independent of Nav2: it reads raw
sensor streams itself, uses its own copy of the LiDAR mount pose (from
config/sensors.yaml, not TF) and never imports any hardware library.

Subscriptions
  /vehicle/ackermann_cmd_request  ackermann_msgs/AckermannDriveStamped  (from Nav2 adapter)
  /manual/ackermann_cmd           ackermann_msgs/AckermannDriveStamped  (teleop, MANUAL_SIM)
  /scan                           sensor_msgs/LaserScan
  /camera/image_raw               sensor_msgs/Image (raw/serialized; only the arrival time is used)
  /wheel/odometry                 nav_msgs/Odometry
  /amcl_pose                      geometry_msgs/PoseWithCovarianceStamped
  /ultrasonic/<name>              sensor_msgs/Range
  /safety/estop_button            std_msgs/Bool  (True latches E-stop; emulates a latching button)
  /behavior/motion_restriction    adas_interfaces/MotionRestriction (behaviour layer; can only LOWER speed)
Publications
  /vehicle/ackermann_cmd          ackermann_msgs/AckermannDriveStamped  (gated command)
  /safety/stop_active             std_msgs/Bool
  /safety/state                   std_msgs/String  (transient-local)
  /safety/status                  std_msgs/String  (JSON, 2 Hz)
  /safety/markers                 visualization_msgs/MarkerArray
Services (std_srvs/Trigger)
  /safety/arm_autonomous  /safety/arm_manual  /safety/disarm  /safety/estop  /safety/reset
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import rclpy.executors
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, Range
from std_msgs.msg import Bool, ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from adas_interfaces.msg import MotionRestriction

from .state_machine import DriveRequest, Inputs, SafetySupervisor, State, SupervisorConfig
from .stop_zone import StopZoneConfig, caution_in_corridor, obstacle_in_zone, scan_to_points, zone_outline

STATE_COLOURS = {
    State.DISARMED: (0.6, 0.6, 0.6),
    State.MANUAL_SIM: (0.2, 0.6, 1.0),
    State.AUTONOMOUS_SIM: (0.1, 0.9, 0.2),
    State.PROTECTIVE_STOP: (1.0, 0.7, 0.0),
    State.EMERGENCY_STOP: (1.0, 0.0, 0.0),
    State.SENSOR_FAULT: (1.0, 0.0, 1.0),
}


class SupervisorNode(Node):
    """Wraps :class:`SafetySupervisor` with ROS I/O."""

    def __init__(self) -> None:
        super().__init__("safety_supervisor")
        p = self.declare_parameter
        self.rate_hz = float(p("rate_hz", 20.0).value)
        camera_required = bool(p("camera_required", True).value)
        timeouts = {"scan": float(p("scan_timeout", 0.6).value),
                    "odometry": float(p("odometry_timeout", 0.3).value)}
        if camera_required:
            timeouts["camera"] = float(p("camera_timeout", 0.6).value)
        else:
            p("camera_timeout", 0.6)
        self.localization_required = bool(p("localization_required", True).value)
        cfg = SupervisorConfig(
            max_speed=float(p("max_speed", 0.5).value),
            allow_reverse=bool(p("allow_reverse", False).value),
            max_steering_angle=math.radians(float(p("max_steering_angle_deg", 30.0).value)),
            sensor_timeouts=timeouts,
            command_timeout=float(p("command_timeout", 0.5).value),
            protective_clear_time=float(p("protective_clear_time", 2.0).value),
            localization_max_std=float(p("localization_max_std", 0.8).value),
        )
        self.zone_cfg = StopZoneConfig(
            front_x=float(p("front_x", 2.05).value), half_width=float(p("half_width", 0.6).value),
            lateral_margin=float(p("lateral_margin", 0.2).value),
            base_length=float(p("zone_base_length", 1.2).value),
            time_headway=float(p("zone_time_headway", 2.0).value),
            max_length=float(p("zone_max_length", 4.0).value), wheelbase=float(p("wheelbase", 1.65).value),
            min_points=int(p("zone_min_points", 2).value),
            near_field_margin=float(p("near_field_margin", 0.45).value),
            near_field_x_min=float(p("near_field_x_min", 0.8).value),
            caution_lateral_margin=float(p("caution_lateral_margin", 1.2).value),
            caution_length=float(p("caution_length", 4.0).value),
            caution_speed=float(p("caution_speed", 0.25).value))
        self.us_stop = float(p("ultrasonic_stop_distance", 0.6).value)
        self.behavior_required = bool(p("behavior_restriction_required", False).value)
        cfg.behavior_timeout = float(p("behavior_restriction_timeout", 0.5).value)
        self.behavior_limit: Optional[float] = None
        self.behavior_reason = ""
        self.behavior_state = ""
        self.behavior_stamp: Optional[float] = None
        self.watchdog_s = float(p("sim_clock_watchdog_s", 3.0).value)
        sensor_file = str(p("sensor_config_file", "").value)
        self.lidar_mount = (2.10, 0.0, 0.0)
        self.front_ultrasonics = ["ultrasonic_front_left", "ultrasonic_front_center", "ultrasonic_front_right"]
        all_ultrasonics = self.front_ultrasonics + ["ultrasonic_rear"]
        if sensor_file and Path(sensor_file).exists():
            s = yaml.safe_load(Path(sensor_file).read_text())
            m = s["lidar"]["mount"]
            self.lidar_mount = (float(m[0]), float(m[1]), float(m[5]))
            all_ultrasonics = [u["name"] for u in s["ultrasonic"]["sensors"]]
            self.front_ultrasonics = [n for n in all_ultrasonics if "front" in n]
        else:
            self.get_logger().warn("sensor_config_file not set; using default LiDAR mount (2.10, 0, 0)")

        self.sup = SafetySupervisor(cfg)
        self.stamps: dict[str, Optional[float]] = {k: None for k in ("scan", "odometry", "camera")}
        self.auto_req: Optional[DriveRequest] = None
        self.manual_req: Optional[DriveRequest] = None
        self.speed_meas = 0.0
        self.loc_std: Optional[float] = None
        self.loc_stamp: Optional[float] = None
        self.scan_points = np.zeros((0, 2))
        self.us_ranges: dict[str, float] = {}
        self.us_stamps: dict[str, float] = {}
        self.last_output = None
        self.obstacle_dist = math.inf
        self._last_sim_now = None
        self._last_sim_advance_wall = time.monotonic()
        self._clock_fault_reported = False
        self._events_logged = 0

        sensor_qos = qos_profile_sensor_data
        self.create_subscription(AckermannDriveStamped, "/vehicle/ackermann_cmd_request", self._on_auto, 10)
        self.create_subscription(AckermannDriveStamped, "/manual/ackermann_cmd", self._on_manual, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)
        self.create_subscription(Image, "/camera/image_raw", self._on_camera, sensor_qos, raw=True)
        self.create_subscription(Odometry, "/wheel/odometry", self._on_odom, 20)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl,
                                 QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        for name in all_ultrasonics:
            self.create_subscription(Range, f"/ultrasonic/{name}",
                                     lambda msg, n=name: self._on_range(n, msg), sensor_qos)
        self.create_subscription(Bool, "/safety/estop_button", self._on_estop_button, 10)
        self.create_subscription(MotionRestriction, "/behavior/motion_restriction", self._on_behavior, 10)

        self.cmd_pub = self.create_publisher(AckermannDriveStamped, "/vehicle/ackermann_cmd", 10)
        self.stop_pub = self.create_publisher(Bool, "/safety/stop_active", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, "/safety/state", latched)
        self.status_pub = self.create_publisher(String, "/safety/status", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/safety/markers", 10)

        for name, cmd in (("arm_autonomous", "ARM_AUTONOMOUS"), ("arm_manual", "ARM_MANUAL"),
                          ("disarm", "DISARM"), ("estop", "ESTOP"), ("reset", "RESET")):
            self.create_service(Trigger, f"/safety/{name}", lambda req, res, c=cmd: self._on_cmd(c, res))

        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.create_timer(0.5, self._publish_status)
        self.create_timer(0.5, self._clock_watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._publish_state()
        self.get_logger().info(
            f"[SAFETY] simulation-only supervisor up. state=DISARMED max_speed={cfg.max_speed} m/s "
            f"critical={list(timeouts)} behaviour restriction required={self.behavior_required}. "
            "NOT A CERTIFIED SAFETY SYSTEM.")

    # ------------------------------------------------------------ callbacks
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_auto(self, msg: AckermannDriveStamped) -> None:
        self.auto_req = DriveRequest(msg.drive.speed, msg.drive.steering_angle, self._now())

    def _on_manual(self, msg: AckermannDriveStamped) -> None:
        self.manual_req = DriveRequest(msg.drive.speed, msg.drive.steering_angle, self._now())

    def _on_scan(self, msg: LaserScan) -> None:
        self.stamps["scan"] = self._now()
        mx, my, myaw = self.lidar_mount
        self.scan_points = scan_to_points(np.asarray(msg.ranges), msg.angle_min, msg.angle_increment,
                                          msg.range_min, msg.range_max, mx, my, myaw)

    def _on_camera(self, _raw: bytes) -> None:
        self.stamps["camera"] = self._now()

    def _on_odom(self, msg: Odometry) -> None:
        self.stamps["odometry"] = self._now()
        self.speed_meas = msg.twist.twist.linear.x

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        c = msg.pose.covariance
        self.loc_std = math.sqrt(max(c[0], c[7], 0.0))
        self.loc_stamp = self._now()

    def _on_range(self, name: str, msg: Range) -> None:
        self.us_ranges[name] = msg.range if math.isfinite(msg.range) else math.inf
        self.us_stamps[name] = self._now()

    def _on_behavior(self, msg: MotionRestriction) -> None:
        # a restriction can only lower the speed: NaN/negative values are treated as a hold
        v = float(msg.max_speed)
        self.behavior_limit = 0.0 if (not math.isfinite(v) or v < 0.0 or msg.hold) else v
        self.behavior_reason = f"{msg.state}:{msg.reason}"[:80]
        self.behavior_state = msg.state
        self.behavior_stamp = self._now()

    def _on_estop_button(self, msg: Bool) -> None:
        if msg.data:
            _, text = self.sup.command("ESTOP", self._now())
            self.get_logger().error(f"[SAFETY] E-STOP button pressed -> {text}")
            self._log_events()
            self._publish_state()

    def _on_cmd(self, cmd: str, res: Trigger.Response) -> Trigger.Response:
        ok, text = self.sup.command(cmd, self._now())
        res.success, res.message = ok, text
        # rclpy forbids one call site logging at different severities -> separate calls
        if ok:
            self.get_logger().info(f"[SAFETY] command {cmd}: OK - {text}")
        else:
            self.get_logger().warn(f"[SAFETY] command {cmd}: REFUSED - {text}")
        self._log_events()
        self._publish_state()
        return res

    # ------------------------------------------------------------- main tick
    def _tick(self) -> None:
        now = self._now()
        self._last_sim_now = now
        self._last_sim_advance_wall = time.monotonic()
        self._clock_fault_reported = False

        steer_for_zone = self.auto_req.steering if self.auto_req else 0.0
        if self.sup.state == State.MANUAL_SIM and self.manual_req:
            steer_for_zone = self.manual_req.steering
        in_zone, dist = obstacle_in_zone(self.scan_points, steer_for_zone, self.speed_meas, self.zone_cfg)
        reason = f"OBSTACLE_IN_STOP_ZONE(lidar {dist:.2f}m)" if in_zone else ""
        for name in self.front_ultrasonics:
            r = self.us_ranges.get(name, math.inf)
            fresh = now - self.us_stamps.get(name, -1e9) < 0.5
            if fresh and r < self.us_stop:
                in_zone = True
                dist = min(dist, r)
                reason = (reason + ";" if reason else "") + f"ULTRASONIC_{name.upper()}({r:.2f}m)"
        self.obstacle_dist = dist
        caution, cdist = caution_in_corridor(self.scan_points, steer_for_zone, self.zone_cfg)

        loc_std = self.loc_std if self.localization_required else 0.0
        out = self.sup.step(Inputs(
            now=now, sensor_stamps=dict(self.stamps), obstacle_in_stop_zone=in_zone, obstacle_reason=reason,
            localization_std=loc_std, localization_stamp=self.loc_stamp,
            autonomous_request=self.auto_req, manual_request=self.manual_req,
            speed_limit=self.zone_cfg.caution_speed if caution else None,
            speed_limit_reason=f"CAUTION_OBSTACLE_NEAR({cdist:.1f}m)" if caution else "",
            behavior_required=self.behavior_required, behavior_limit=self.behavior_limit,
            behavior_reason=self.behavior_reason, behavior_stamp=self.behavior_stamp))
        prev_state = self.last_output.state if self.last_output else None
        self.last_output = out

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.drive.speed = float(out.speed)
        cmd.drive.steering_angle = float(out.steering)
        self.cmd_pub.publish(cmd)
        self.stop_pub.publish(Bool(data=bool(out.stop_active)))
        if out.state != prev_state:
            self._log_events()
            self._publish_state()
        self._publish_markers(out, steer_for_zone)

    def _clock_watchdog(self) -> None:
        """Wall-clock check that simulation time keeps advancing."""
        if time.monotonic() - self._last_sim_advance_wall > self.watchdog_s and not self._clock_fault_reported:
            self._clock_fault_reported = True
            if self.sup.state in (State.MANUAL_SIM, State.AUTONOMOUS_SIM, State.PROTECTIVE_STOP):
                self.get_logger().error("[SAFETY] simulation clock stalled -> commanding stop")
            # Publish a stop directly: the sim-time tick is not running.
            cmd = AckermannDriveStamped()
            cmd.header.frame_id = "base_link"
            self.cmd_pub.publish(cmd)
            self.stop_pub.publish(Bool(data=True))

    # -------------------------------------------------------------- outputs
    def _log_events(self) -> None:
        for ev in self.sup.events[self._events_logged:]:
            text = f"[SAFETY] t={ev.stamp:.2f}s {ev.from_state.value} -> {ev.to_state.value} ({ev.reason})"
            if ev.to_state in (State.EMERGENCY_STOP, State.SENSOR_FAULT):
                self.get_logger().error(text)
            elif ev.to_state == State.PROTECTIVE_STOP:
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        self._events_logged = len(self.sup.events)

    def _publish_state(self) -> None:
        self.state_pub.publish(String(data=self.sup.state.value))

    def _publish_status(self) -> None:
        now = self._now()
        out = self.last_output
        status = {
            "stamp": round(now, 3),
            "state": self.sup.state.value,
            "reasons": out.reasons if out else [],
            "hold_reason": out.hold_reason if out else "",
            "commanded_speed": round(out.speed, 3) if out else 0.0,
            "measured_speed": round(self.speed_meas, 3),
            "obstacle_distance_m": None if not math.isfinite(self.obstacle_dist) else round(self.obstacle_dist, 2),
            "localization_std_m": None if self.loc_std is None else round(self.loc_std, 3),
            "sensor_age_s": {k: (None if v is None else round(now - v, 3)) for k, v in self.stamps.items()},
            "ultrasonic_m": {k: round(v, 2) for k, v in self.us_ranges.items()},
            "events": len(self.sup.events),
            "behavior": {"required": self.behavior_required, "state": self.behavior_state,
                         "limit": None if self.behavior_limit is None else round(self.behavior_limit, 3),
                         "age_s": None if self.behavior_stamp is None else round(now - self.behavior_stamp, 3)},
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def _publish_markers(self, out, steering: float) -> None:
        stamp = self.get_clock().now().to_msg()
        r, g, b = STATE_COLOURS[out.state]
        text = Marker()
        text.header.frame_id = "base_link"
        text.header.stamp = stamp
        text.ns, text.id, text.type, text.action = "safety_state", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.z = 0.8, 2.6
        text.scale.z = 0.6
        text.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
        label = out.state.value
        if out.reasons and out.state != State.AUTONOMOUS_SIM:
            label += "\n" + out.reasons[0][:48]
        elif out.hold_reason:
            label += "\n" + out.hold_reason
        text.text = label
        zone = Marker()
        zone.header.frame_id = "base_link"
        zone.header.stamp = stamp
        zone.ns, zone.id, zone.type, zone.action = "stop_zone", 1, Marker.LINE_STRIP, Marker.ADD
        zone.scale.x = 0.06
        hit = out.state == State.PROTECTIVE_STOP
        zone.color = ColorRGBA(r=1.0, g=0.1 if hit else 0.8, b=0.0, a=0.9)
        zone.points = [Point(x=x, y=y, z=0.05) for x, y in zone_outline(steering, self.speed_meas, self.zone_cfg)]
        self.marker_pub.publish(MarkerArray(markers=[text, zone]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SupervisorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
