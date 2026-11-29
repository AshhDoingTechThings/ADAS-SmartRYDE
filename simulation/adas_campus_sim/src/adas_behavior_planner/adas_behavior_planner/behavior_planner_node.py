"""ROS 2 node: pedestrian-aware behaviour + local trajectory planning (restricts motion only).

Subscriptions
  /perception/tracked_obstacles   adas_interfaces/TrackedObstacleArray
  /route/state                    adas_interfaces/RouteState
  /safety/state                   std_msgs/String (transient local)
  /odometry/filtered              nav_msgs/Odometry (speed)
  TF map -> base_footprint
Publications (none of them is a vehicle command)
  /behavior/motion_restriction    adas_interfaces/MotionRestriction  -> safety_supervisor (can only LOWER speed)
  /speed_limit                    nav2_msgs/SpeedLimit                -> Nav2 controller_server (cooperative)
  /behavior/keepout_mask          nav_msgs/OccupancyGrid (transient local) -> Nav2 KeepoutFilter (global costmap)
  /behavior/state                 adas_interfaces/BehaviorState
  /behavior/local_plan            adas_interfaces/LocalPlan
  /behavior/markers               visualization_msgs/MarkerArray
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import rclpy.executors
from adas_interfaces.msg import (BehaviorState, CandidateTrajectory, ChecklistItem, LocalPlan, MotionRestriction,
                                 RouteState, TrackedObstacleArray)
from geometry_msgs.msg import Point
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .decision import DecisionConfig, Inputs, Output, PedestrianBehavior
from .drivable import DrivableGrid, GeometryConfig
from .geometry import Footprint, point_in_polygon, resample
from .local_planner import LocalPlanner, ObstacleView, PlannerConfig


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _declare_dataclass(node: Node, obj, prefix: str) -> None:
    for name, f in obj.__dataclass_fields__.items():
        val = getattr(obj, name)
        if isinstance(val, (bool, int, float, str)):
            setattr(obj, name, type(val)(node.declare_parameter(prefix + name, val).value))


class BehaviorPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("behavior_planner")
        p = self.declare_parameter
        pc = PlannerConfig()
        dc = DecisionConfig()
        _declare_dataclass(self, pc, "planner.")
        _declare_dataclass(self, dc, "decision.")
        fp = [float(v) for v in p("footprint", [2.10, 0.40, 0.65, 0.05]).value]
        pc.footprint = Footprint(*fp)
        # the behaviour layer may never raise the established simulation cap
        sim_cap = float(p("max_speed", 0.5).value)
        for c in (pc, dc):
            c.max_speed = min(c.max_speed, sim_cap)
            c.approach_speed = min(c.approach_speed, sim_cap)
            c.bypass_speed = min(c.bypass_speed, sim_cap)
        mask_yaml = str(p("keepout_mask_yaml", "").value)
        geometry_file = str(p("drivable_geometry_file", "").value)
        self.lidar_mount = [float(v) for v in p("lidar_mount", [2.10, 0.0]).value]
        self.rate = float(p("rate_hz", 10.0).value)
        self.tracks_timeout = float(p("tracks_timeout", 0.6).value)
        self.mask_res = float(p("mask_resolution", 0.2).value)
        self.mask_size = float(p("mask_size", 40.0).value)

        grid = DrivableGrid.from_mask_yaml(mask_yaml) if mask_yaml and Path(mask_yaml).exists() else None
        geo = GeometryConfig.load(geometry_file)
        if grid is None:
            self.get_logger().warn("no keep-out mask: every bypass will be rejected (NO_DRIVABLE_AREA_MODEL)")
        self.behavior = PedestrianBehavior(LocalPlanner(pc, grid, geo), dc)
        self.sim_cap = sim_cap

        self.tracks: Optional[TrackedObstacleArray] = None
        self.tracks_stamp: Optional[float] = None
        self.route: Optional[RouteState] = None
        self.route_orig = np.zeros((0, 2))
        self.route_active = np.zeros((0, 2))
        self.sup_state = "UNKNOWN"
        self.speed = 0.0
        self.last_mask_key = None
        self.replan_patch_until = 0.0
        self.replan_patch: Optional[tuple[float, float]] = None
        self.tick_count = 0
        self.last_out: Optional[Output] = None

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TrackedObstacleArray, "/perception/tracked_obstacles", self._on_tracks, 10)
        self.create_subscription(RouteState, "/route/state", self._on_route, 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "sup_state", m.data), latched)
        self.create_subscription(Odometry, "/odometry/filtered", lambda m: setattr(self, "speed", m.twist.twist.linear.x),
                                 20)
        self.restr_pub = self.create_publisher(MotionRestriction, "/behavior/motion_restriction", 10)
        self.speed_pub = self.create_publisher(SpeedLimit, "/speed_limit", latched)
        self.mask_pub = self.create_publisher(OccupancyGrid, "/behavior/keepout_mask", latched)
        self.state_pub = self.create_publisher(BehaviorState, "/behavior/state", 10)
        self.plan_pub = self.create_publisher(LocalPlan, "/behavior/local_plan", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/behavior/markers", 10)
        self._publish_mask([], [], force=True)
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info(
            f"[BEHAVIOR] up. cap {self.sim_cap} m/s, approach {dc.approach_speed}, bypass {dc.bypass_speed}, "
            f"human clearance {pc.human_clearance} m, geometry {geo.status} (bypass "
            f"{'allowed' if geo.bypass_allowed else 'DISABLED'}). Restricts motion only; never commands.")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_tracks(self, msg: TrackedObstacleArray) -> None:
        self.tracks = msg
        self.tracks_stamp = self._now()

    def _on_route(self, msg: RouteState) -> None:
        self.route = msg
        self.route_orig = resample(np.array([[p.pose.position.x, p.pose.position.y] for p in msg.original_route.poses])
                                   .reshape(-1, 2), 0.5) if msg.original_route.poses else np.zeros((0, 2))
        self.route_active = np.array([[p.pose.position.x, p.pose.position.y]
                                      for p in msg.active_route.poses]).reshape(-1, 2)

    def _ego(self) -> Optional[tuple[float, float, float]]:
        try:
            tr = self.tf.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return None
        return (tr.transform.translation.x, tr.transform.translation.y, _yaw(tr.transform.rotation))

    @staticmethod
    def _views(arr: Optional[TrackedObstacleArray]) -> list[ObstacleView]:
        out = []
        if arr is None:
            return out
        for o in arr.obstacles:
            out.append(ObstacleView(
                id=int(o.id), cls=o.semantic_class, person_like=bool(o.person_possible or o.semantic_class == "PERSON"),
                pos=np.array([o.position.x, o.position.y]), vel=np.array([o.velocity.x, o.velocity.y]),
                radius=float(o.radius), hull=np.array([[q.x, q.y] for q in o.hull]).reshape(-1, 2), motion=o.motion,
                speed=float(o.speed), stationary_time=float(o.stationary_time), position_std=float(o.position_std),
                tracking_confidence=float(o.tracking_confidence), class_confidence=float(o.class_confidence),
                camera_confirmed=bool(o.camera_confirmed), conflict=bool(o.sensor_conflict),
                conflict_reason=o.conflict_reason, distance=float(o.distance), pred_dt=float(o.prediction_dt),
                pred_pos=np.array([[q.x, q.y] for q in o.predicted_positions]).reshape(-1, 2),
                pred_r=np.array(list(o.predicted_radii), dtype=float)))
        return out

    # ------------------------------------------------------------------ tick
    def _tick(self) -> None:
        now = self._now()
        ego = self._ego()
        arr = self.tracks
        fresh = self.tracks_stamp is not None and now - self.tracks_stamp <= self.tracks_timeout
        if ego is None:
            self._publish_restriction(0.0, True, "NO_LOCALIZATION", "no map->base_footprint transform")
            return
        r = self.route
        lidar_xy = (ego[0] + self.lidar_mount[0] * math.cos(ego[2]) - self.lidar_mount[1] * math.sin(ego[2]),
                    ego[1] + self.lidar_mount[0] * math.sin(ego[2]) + self.lidar_mount[1] * math.cos(ego[2]))
        inp = Inputs(
            now=now, ego=ego, speed=self.speed, supervisor_state=self.sup_state,
            has_route=bool(r and r.has_route), navigation_status=r.navigation_status if r else "IDLE",
            original_route=self.route_orig, active_route=self.route_active,
            destination_id=int(r.destination_id) if r else 0,
            distance_to_goal=float(r.distance_remaining) if r else 0.0,
            obstacles=self._views(arr) if fresh else [],
            lidar_ok=bool(arr.lidar_ok) if arr and fresh else False,
            camera_ok=bool(arr.camera_ok) if arr and fresh else False,
            localization_ok=bool(arr.localization_ok) if arr and fresh else False,
            calibration_valid=bool(arr.calibration_valid) if arr else False,
            tracks_fresh=fresh, lidar_xy=lidar_xy)
        out = self.behavior.step(inp)
        self.last_out = out
        self._publish_restriction(out.speed_cap, out.hold, out.state, ";".join(out.reasons[:3]) or out.decision)
        self._publish_speed_limit(out.speed_cap)
        if out.request_replan and len(self.route_active) >= 2:
            self._arm_replan_patch(ego)
        patch = [(self.replan_patch[0], self.replan_patch[1], 0.6)] if self.replan_patch and now < self.replan_patch_until \
            else []
        if self.replan_patch and now >= self.replan_patch_until:
            self.replan_patch = None
        self._publish_mask(out.keepout_discs + patch, out.keepout_polygons)
        self._publish_state(out, inp)
        self.tick_count += 1
        if self.tick_count % 5 == 0:          # display topics at 2 Hz
            self._publish_plan(out)
            self._publish_markers(out)
        if out.previous_state != getattr(self, "_logged_prev", None) or out.state != getattr(self, "_logged_state", None):
            if out.state != getattr(self, "_logged_state", None):
                self.get_logger().info(f"[BEHAVIOR] {out.previous_state} -> {out.state} | cap {out.speed_cap:.2f} | "
                                       f"{'; '.join(out.reasons[:2])} | {out.explanation}")
            self._logged_prev, self._logged_state = out.previous_state, out.state

    def _arm_replan_patch(self, ego) -> None:
        """Mark a short lethal patch on the stale detour so Nav2's IsPathValid fails and the planner replans."""
        from .geometry import project_many
        a = self.route_active
        d = np.hypot(a[:, 0] - ego[0], a[:, 1] - ego[1])
        ahead = a[(d > 3.0) & (d < 20.0)]
        if len(ahead) == 0 or len(self.route_orig) < 2:
            return
        dev = np.abs(project_many(self.route_orig, ahead)[:, 1])
        i = int(np.argmax(dev))
        self.replan_patch = (float(ahead[i, 0]), float(ahead[i, 1]))
        self.replan_patch_until = self._now() + 2.0
        self.get_logger().info(f"[BEHAVIOR] obstacle cleared but Nav2 plan still detours {dev[i]:.1f} m "
                               f"-> requesting a replan towards the original route")

    # ------------------------------------------------------------------ outputs
    def _publish_restriction(self, cap: float, hold: bool, state: str, reason: str) -> None:
        m = MotionRestriction()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.max_speed = float(min(max(cap, 0.0), self.sim_cap))
        m.hold = bool(hold or m.max_speed == 0.0)
        m.state, m.reason = state, reason
        self.restr_pub.publish(m)

    def _publish_speed_limit(self, cap: float) -> None:
        key = round(cap, 2)
        if key == getattr(self, "_last_speed_key", None):
            return
        self._last_speed_key = key
        m = SpeedLimit()
        m.header.stamp = self.get_clock().now().to_msg()
        m.percentage = False
        # Nav2 treats 0.0 as "no limit"; the supervisor enforces the hold, Nav2 only gets a crawl value
        m.speed_limit = float(max(cap, 0.05))
        self.speed_pub.publish(m)

    def _publish_mask(self, discs: list, polys: list, force: bool = False) -> None:
        # quantised key + 1 Hz limit: track jitter must not make Nav2 reprocess the filter mask every tick;
        # appearing / disappearing shapes are published immediately
        q = 0.25
        key = (tuple((round(x / q), round(y / q), round(r / q)) for x, y, r in discs),
               tuple(tuple(np.round(p / q).astype(int).ravel()) for p in polys))
        if key == self.last_mask_key and not force:
            return
        now = self._now()
        count_changed = self.last_mask_key is None or (len(key[0]), len(key[1])) != (len(self.last_mask_key[0]),
                                                                                       len(self.last_mask_key[1]))
        if not force and not count_changed and now - getattr(self, "_last_mask_pub", -1e9) < 1.0:
            return
        self._last_mask_pub = now
        self.last_mask_key = key
        res = self.mask_res
        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.info.resolution = res
        if not discs and not polys:
            m.info.width = m.info.height = 2
            m.info.origin.position.x, m.info.origin.position.y = -10000.0, -10000.0
            m.info.origin.orientation.w = 1.0
            m.data = [0] * 4
            self.mask_pub.publish(m)
            return
        pts = [np.array([[x, y]]) for x, y, _ in discs] + list(polys)
        allp = np.vstack(pts)
        cx, cy = float(np.mean(allp[:, 0])), float(np.mean(allp[:, 1]))
        n = int(self.mask_size / res)
        ox, oy = cx - self.mask_size / 2, cy - self.mask_size / 2
        m.info.width = m.info.height = n
        m.info.origin.position.x, m.info.origin.position.y = ox, oy
        m.info.origin.orientation.w = 1.0
        xs = ox + (np.arange(n) + 0.5) * res
        gx, gy = np.meshgrid(xs, oy + (np.arange(n) + 0.5) * res)
        grid = np.zeros((n, n), dtype=np.int8)
        for x, y, r in discs:
            grid[(gx - x) ** 2 + (gy - y) ** 2 <= r * r] = 100
        flat = np.column_stack([gx.ravel(), gy.ravel()])
        for poly in polys:
            lo, hi = poly.min(axis=0), poly.max(axis=0)
            box = (flat[:, 0] >= lo[0]) & (flat[:, 0] <= hi[0]) & (flat[:, 1] >= lo[1]) & (flat[:, 1] <= hi[1])
            idx = np.nonzero(box)[0]
            if len(idx):
                inside = point_in_polygon(flat[idx], poly)
                g = grid.ravel()
                g[idx[inside]] = 100
                grid = g.reshape(n, n)
        m.data = grid.ravel().tolist()
        self.mask_pub.publish(m)

    def _publish_state(self, out: Output, inp: Inputs) -> None:
        m = BehaviorState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.state, m.previous_state, m.time_in_state = out.state, out.previous_state, float(out.time_in_state)
        m.decision, m.bypass_side, m.speed_cap = out.decision, out.bypass_side, float(out.speed_cap)
        if out.primary is not None:
            m.primary_obstacle_id = int(out.primary.id)
            m.primary_obstacle_class = out.primary.cls
            m.primary_obstacle_distance = float(out.primary.distance)
        m.obstacle_in_route = bool(out.obstacle_in_route)
        m.explanation = out.explanation
        m.reasons = list(out.reasons)
        m.left_bypass_status, m.right_bypass_status = out.left_status, out.right_status
        m.checklist = [ChecklistItem(number=i.number, name=i.name, passed=i.passed, detail=i.detail)
                       for i in out.checklist]
        m.rejoin_status = out.rejoin_status
        m.supervisor_state = inp.supervisor_state
        m.distance_to_goal = float(inp.distance_to_goal)
        c = out.counters
        m.bypasses_started, m.bypasses_completed = c["bypasses_started"], c["bypasses_completed"]
        m.bypasses_aborted, m.bypasses_rejected = c["bypasses_aborted"], c["bypasses_rejected"]
        self.state_pub.publish(m)

    def _publish_plan(self, out: Output) -> None:
        m = LocalPlan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.selected_index = -1
        for i, c in enumerate(out.candidates):
            ct = CandidateTrajectory()
            ct.name = c.name
            ct.path = [Point(x=float(x), y=float(y), z=0.0) for x, y in c.path[::2]]
            ct.speed, ct.lateral_offset, ct.valid = float(c.speed), float(c.offset), bool(c.valid)
            ct.rejection_reasons = list(c.reasons)
            ct.cost = float(c.cost) if math.isfinite(c.cost) else -1.0
            ct.cost_terms = list(c.terms.keys())
            ct.cost_values = [float(v) for v in c.terms.values()]
            ct.min_person_clearance = float(c.min_person_clearance) if math.isfinite(c.min_person_clearance) else -1.0
            ct.min_obstacle_clearance = float(c.min_obstacle_clearance) if math.isfinite(c.min_obstacle_clearance) \
                else -1.0
            ct.max_curvature = float(c.max_curvature)
            m.candidates.append(ct)
            if out.selected == c.name:
                m.selected_index = i
        m.selected_name = out.selected or ""
        m.nav2_plan_validated = bool(out.nav2_plan_valid)
        m.nav2_plan_violations = list(out.nav2_violations)
        self.plan_pub.publish(m)

    def _publish_markers(self, out: Output) -> None:
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        stamp = self.get_clock().now().to_msg()
        for i, c in enumerate(out.candidates):
            if len(c.path) < 2:
                continue
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = "map", stamp
            mk.ns, mk.id, mk.type, mk.action = "candidates", i, Marker.LINE_STRIP, Marker.ADD
            mk.pose.orientation.w = 1.0
            sel = out.selected == c.name
            mk.scale.x = 0.12 if sel else 0.05
            mk.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0) if sel else (
                ColorRGBA(r=0.3, g=0.7, b=1.0, a=0.6) if c.valid else ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.5))
            mk.points = [Point(x=float(x), y=float(y), z=0.08) for x, y in c.path[::2]]
            ma.markers.append(mk)
        txt = Marker()
        txt.header.frame_id, txt.header.stamp = "base_footprint", stamp
        txt.ns, txt.id, txt.type, txt.action = "behavior_state", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        txt.pose.position.x, txt.pose.position.z = 0.8, 3.4
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.45
        txt.color = ColorRGBA(r=0.9, g=0.9, b=1.0, a=1.0)
        txt.text = f"{out.state} cap {out.speed_cap:.2f}" + (f"\n{out.reasons[0][:50]}" if out.reasons else "")
        ma.markers.append(txt)
        self.marker_pub.publish(ma)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BehaviorPlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
