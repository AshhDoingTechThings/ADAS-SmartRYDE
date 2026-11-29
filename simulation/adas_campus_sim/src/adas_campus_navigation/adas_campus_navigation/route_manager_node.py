"""ROS 2 node: global route manager (observes Nav2; never plans or commands).

Subscriptions
  /plan                                   nav_msgs/Path   (Nav2 planner_server, Smac Hybrid-A*)
  /navigate_to_pose/_action/status        action_msgs/GoalStatusArray
  TF map -> base_footprint
Publications
  /route/state                            adas_interfaces/RouteState (2 Hz and on every plan)
  /route/original_path                    nav_msgs/Path (transient local; frozen per destination)
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import rclpy
import rclpy.executors
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from adas_interfaces.msg import RouteState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .route_manager import RouteManager

STATUS_NAMES = {GoalStatus.STATUS_ACCEPTED: "ACTIVE", GoalStatus.STATUS_EXECUTING: "ACTIVE",
                GoalStatus.STATUS_CANCELING: "ACTIVE", GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                GoalStatus.STATUS_CANCELED: "CANCELED", GoalStatus.STATUS_ABORTED: "ABORTED"}


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RouteManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("route_manager")
        geometry_file = str(self.declare_parameter("drivable_geometry_file", "").value)
        self.geometry_status = "MISSING"
        if geometry_file and Path(geometry_file).exists():
            self.geometry_status = str(yaml.safe_load(Path(geometry_file).read_text()).get("status", "UNKNOWN"))
        self.rm = RouteManager()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PathMsg, "/plan", self._on_plan, 5)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self._on_status, latched)
        self.state_pub = self.create_publisher(RouteState, "/route/state", 10)
        self.orig_pub = self.create_publisher(PathMsg, "/route/original_path", latched)
        self.create_timer(0.2, self._pose_tick)
        self.create_timer(0.5, self._publish)
        self._published_dest = -1
        self._path_cache: dict[str, tuple[int, PathMsg]] = {}
        self.get_logger().info(f"[ROUTE] route manager up (geometry status {self.geometry_status})")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_plan(self, msg: PathMsg) -> None:
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        yaw = _yaw(msg.poses[-1].pose.orientation) if msg.poses else 0.0
        kind = self.rm.on_plan(pts, yaw, self._now())
        if kind == "NEW_DESTINATION":
            st = self.rm.st
            self.get_logger().info(f"[ROUTE] destination #{st.destination_id} at ({st.destination[0]:.1f}, "
                                   f"{st.destination[1]:.1f}); original route {st.route_length:.1f} m")
        if kind != "IGNORED":
            self._publish()

    def _on_status(self, msg: GoalStatusArray) -> None:
        if not msg.status_list:
            return
        latest = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
        self.rm.on_navigation_status(STATUS_NAMES.get(latest.status, "IDLE"))

    def _pose_tick(self) -> None:
        try:
            tr = self.tf.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return
        self.rm.on_pose(tr.transform.translation.x, tr.transform.translation.y)

    def _path_msg(self, pts: np.ndarray) -> PathMsg:
        m = PathMsg()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        return m

    def _publish(self) -> None:
        st = self.rm.st
        msg = RouteState()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.has_route = st.has_route
        msg.destination_id, msg.route_version = st.destination_id, st.route_version
        if st.destination is not None:
            msg.destination.position.x, msg.destination.position.y = st.destination[0], st.destination[1]
            msg.destination.orientation.z = math.sin(st.destination[2] / 2)
            msg.destination.orientation.w = math.cos(st.destination[2] / 2)
        # Path messages are rebuilt only when the route changes (they are large; the status fields are cheap)
        for name, pts in (("original", st.original), ("active", st.active)):
            key = st.route_version * 1000 + st.destination_id if name == "active" else st.destination_id
            if self._path_cache.get(name, (None,))[0] != key:
                self._path_cache[name] = (key, self._path_msg(pts))
        msg.original_route = self._path_cache["original"][1]
        msg.active_route = self._path_cache["active"][1]
        msg.replan_count = st.replan_count
        msg.last_replan_interval = float(st.last_replan_interval)
        msg.route_length = float(st.route_length)
        msg.distance_remaining = float(st.distance_remaining)
        msg.progress = float(st.progress)
        msg.deviation_from_original = float(st.deviation_from_original)
        msg.active_route_max_deviation = float(st.active_route_max_deviation)
        msg.destination_preserved = bool(st.destination_preserved)
        msg.navigation_status = st.navigation_status
        msg.geometry_status = self.geometry_status
        self.state_pub.publish(msg)
        if st.destination_id != self._published_dest and st.has_route:
            self._published_dest = st.destination_id
            self.orig_pub.publish(msg.original_route)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RouteManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
