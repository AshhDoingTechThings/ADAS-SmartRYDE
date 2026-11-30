"""Scenario runner: drives one repeatable test scenario end-to-end and writes
a pass/fail JSON report using Gazebo ground truth (never the robot's own
estimate) for safety metrics.

Usage (normally started by campus_sim.launch.py scenario:=<name>):
  ros2 run adas_campus_navigation scenario_runner --ros-args \
      -p scenario:=clear_road -p scenarios_file:=... -p waypoints_file:=... -p results_dir:=...
Exit code 0 = all checks passed, 1 = failure, 2 = setup error.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

import numpy as np
import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path as PathMsg
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

from adas_interfaces.msg import BehaviorState, RouteState

from . import scenario_metrics as M

CART = "adas_golf_cart"
BYPASS_STATES = ("BYPASS_LEFT", "BYPASS_RIGHT", "PASSING_OBSTACLE", "REJOIN_GLOBAL_ROUTE")
ACTOR_TOPICS = ("pedestrian_1", "pedestrian_2", "oncoming_vehicle_1")


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Check:
    def __init__(self, name: str, passed: bool, value: Any = None, threshold: Any = None, note: str = ""):
        self.d = {"name": name, "passed": bool(passed), "value": value, "threshold": threshold, "note": note}


class ScenarioRunner(Node):
    def __init__(self) -> None:
        super().__init__("scenario_runner")
        p = self.declare_parameter
        self.scenario_name = str(p("scenario", "clear_road").value)
        self.scen_all = yaml.safe_load(Path(str(p("scenarios_file", "").value)).read_text())
        self.wps = yaml.safe_load(Path(str(p("waypoints_file", "").value)).read_text())
        self.results_dir = Path(str(p("results_dir", "/tmp/adas_results").value))
        self.world = str(p("world_name", "campus_provisional").value)
        self.models_dir = Path(str(p("models_dir", "").value))
        self.max_speed = float(p("max_speed", 0.5).value)
        self.min_turn_radius_planner = float(p("planner_min_turning_radius", 3.2).value)
        self.wheelbase = float(p("wheelbase", 1.65).value)
        self.max_steer = math.radians(float(p("max_steering_angle_deg", 30.0).value))
        self.front_x = float(p("front_x", 2.05).value)
        self.rear_x = float(p("rear_overhang", 0.35).value)
        self.half_width = float(p("half_width", 0.60).value)
        self.wheelbase_front = self.wheelbase
        self.drivable = None
        mask_yaml = str(p("keepout_mask_yaml", "").value)
        if mask_yaml and Path(mask_yaml).exists():
            from .campus_geometry import read_pgm
            my = yaml.safe_load(Path(mask_yaml).read_text())
            img = read_pgm(Path(mask_yaml).parent / my["image"])[::-1, :]
            self.drivable = (img >= 128, float(my["resolution"]), float(my["origin"][0]), float(my["origin"][1]))

        aliases = self.scen_all.get("aliases", {})
        self.key = aliases.get(self.scenario_name, self.scenario_name)
        if self.key not in self.scen_all["scenarios"]:
            raise ValueError(f"unknown scenario {self.scenario_name!r}")
        self.cfg = dict(self.scen_all["defaults"])
        self.cfg.update(self.scen_all["scenarios"][self.key])

        # ---- state recorded from topics
        self.lock = threading.Lock()
        self.gt: dict[str, tuple[float, float, float]] = {}
        self.gt_hist: list[tuple[float, float, float, float]] = []   # t, x, y, yaw of the cart
        self.state = "UNKNOWN"
        self.state_hist: list[tuple[float, str]] = []
        self.status: dict[str, Any] = {}
        self.plan_pts: list[tuple[float, float]] = []
        self.max_plan_curv = 0.0
        self.steer_cmd_max = 0.0
        self.throttle = 0.0
        self.brake = 0.0
        self.request_speed = 0.0
        self.amcl_std: Optional[float] = None
        self.amcl_xy: Optional[tuple[float, float]] = None
        # diagnostics: localisation error and cross-track error w.r.t. the current Nav2 plan
        self.max_loc_err = (0.0, None)          # (metres, (x, y) where it happened)
        self.max_xtrack_gt = (0.0, None)        # ground-truth rear axle -> plan
        self.max_xtrack_est = (0.0, None)       # AMCL estimate -> plan
        self.perception: dict[str, Any] = {}
        self.log_lines: list[str] = []
        self.obstacles: list[dict[str, Any]] = []
        self.min_clearance = math.inf
        self.max_gt_speed = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/safety/state", self._on_state, latched)
        self.create_subscription(String, "/safety/status", self._on_status, 10)
        self.create_subscription(TFMessage, "/sim/ground_truth/poses", self._on_gt, 50)
        self.create_subscription(PathMsg, "/plan", self._on_plan, 5)
        self.create_subscription(Float32, "/vehicle/steering_command", self._on_steer, 20)
        self.create_subscription(Float32, "/vehicle/throttle_position", lambda m: setattr(self, "throttle", m.data), 20)
        self.create_subscription(Float32, "/vehicle/brake_position", lambda m: setattr(self, "brake", m.data), 20)
        self.create_subscription(AckermannDriveStamped, "/vehicle/ackermann_cmd_request",
                                 lambda m: setattr(self, "request_speed", m.drive.speed), 20)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, latched)
        self.create_subscription(String, "/perception/status", lambda m: setattr(self, "perception", json.loads(m.data)),
                                 latched)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.ped_pub = self.create_publisher(Twist, "/model/pedestrian_1/cmd_vel", 10)
        self.actor_pubs = {n: (self.ped_pub if n == "pedestrian_1" else
                               self.create_publisher(Twist, f"/model/{n}/cmd_vel", 10)) for n in ACTOR_TOPICS}
        # behaviour layer observation (evaluation only; the runner never feeds anything back)
        self.behavior: Optional[BehaviorState] = None
        self.behavior_hist: list[tuple[float, str]] = []
        self.behavior_log: list[dict[str, Any]] = []
        self.behavior_empty_wait_reasons = 0
        self.behavior_cap_in_bypass: list[tuple[float, str, float]] = []
        self.route_state: Optional[RouteState] = None
        self.max_route_deviation = 0.0
        self.max_route_deviation_outside_bypass = 0.0
        self.replan_intervals: list[float] = []
        self._last_route_version = 0
        self.destination_ids: set[int] = set()
        self.destination_lost = False
        self.ped_names: list[str] = []
        self.human_clearance = float(p("human_clearance", 1.0).value)
        self.min_ped_clearance = math.inf
        self.min_ped_clearance_moving = math.inf
        self.unsafe_bypass_ticks = 0
        self.unsafe_bypass_notes: list[str] = []
        self.restricted_during_bypass = 0
        self.fault_active = False
        self.bypass_during_fault = 0
        self.event_log: list[dict[str, Any]] = []
        self.actor_hist: dict[str, list[tuple[float, float, float]]] = {}
        self.actor_ahead_violations: dict[str, int] = {}
        self.create_subscription(BehaviorState, "/behavior/state", self._on_behavior, 10)
        self.create_subscription(RouteState, "/route/state", self._on_route_state, 10)
        self.srv = {n: self.create_client(Trigger, f"/safety/{n}") for n in
                    ("arm_autonomous", "arm_manual", "disarm", "estop", "reset")}
        self.fault = {n: self.create_client(SetBool, f"/fault_injector/drop_{n}")
                      for n in ("scan", "camera", "odometry", "semantic")}
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.goal_handle = None
        self.goal_status: Optional[int] = None

    # ------------------------------------------------------------ callbacks
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: String) -> None:
        with self.lock:
            if msg.data != self.state:
                self.state = msg.data
                self.state_hist.append((round(self.now(), 2), msg.data))

    def _on_status(self, msg: String) -> None:
        self.status = json.loads(msg.data)

    def _on_behavior(self, msg: BehaviorState) -> None:
        t = round(self.now(), 2)
        prev = self.behavior
        self.behavior = msg
        if not self.behavior_hist or self.behavior_hist[-1][1] != msg.state:
            self.behavior_hist.append((t, msg.state))
        if prev is None or prev.state != msg.state or prev.explanation != msg.explanation:
            self.behavior_log.append({"t": t, "state": msg.state, "decision": msg.decision, "cap": round(msg.speed_cap, 2),
                                      "explanation": msg.explanation, "reasons": list(msg.reasons[:4]),
                                      "left": msg.left_bypass_status[:120], "right": msg.right_bypass_status[:120]})
            self.behavior_log = self.behavior_log[-400:]
        if msg.state == "WAIT_FOR_CLEAR_PATH" and not (msg.reasons and msg.explanation):
            self.behavior_empty_wait_reasons += 1
        if msg.state in BYPASS_STATES:
            self.behavior_cap_in_bypass.append((t, msg.state, msg.speed_cap))
            self.behavior_cap_in_bypass = self.behavior_cap_in_bypass[-2000:]
            if self.fault_active and msg.speed_cap > 0.0:
                self.bypass_during_fault += 1

    def _on_route_state(self, msg: RouteState) -> None:
        self.route_state = msg
        if msg.has_route:
            self.destination_ids.add(int(msg.destination_id))
            self.max_route_deviation = max(self.max_route_deviation, float(msg.deviation_from_original))
            b = self.behavior.state if self.behavior else ""
            if b not in BYPASS_STATES and b not in ("PROTECTIVE_STOP", "EMERGENCY_STOP"):
                self.max_route_deviation_outside_bypass = max(self.max_route_deviation_outside_bypass,
                                                              float(msg.deviation_from_original))
            if msg.route_version != self._last_route_version and msg.route_version > 1:
                self.replan_intervals.append(round(float(msg.last_replan_interval), 2))
            self._last_route_version = msg.route_version
            if not msg.destination_preserved:
                self.destination_lost = True

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        c = msg.pose.covariance
        self.amcl_std = math.sqrt(max(c[0], c[7], 0.0))
        self.amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_plan(self, msg: PathMsg) -> None:
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if len(pts) >= 3:
            self.plan_pts = pts
            self.max_plan_curv = max(self.max_plan_curv, M.max_path_curvature(pts, 0.5))

    def _on_steer(self, msg: Float32) -> None:
        self.steer_cmd_max = max(self.steer_cmd_max, abs(msg.data))

    def _on_gt(self, msg: TFMessage) -> None:
        t = None
        for tr in msg.transforms:
            name = tr.child_frame_id.split("::")[-1]
            q = tr.transform.rotation
            self.gt[name] = (tr.transform.translation.x, tr.transform.translation.y, yaw_of(q))
            if name == CART:
                # simulation timestamp of the pose itself (not arrival time -> no transport jitter)
                t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        if CART in self.gt and t is not None:
            if t <= 0.0:
                t = self.now()
            x, y, yaw = self.gt[CART]
            with self.lock:
                if not self.gt_hist or t - self.gt_hist[-1][0] >= 0.1:
                    self.gt_hist.append((t, x, y, yaw))
                    # speed over a >= 0.5 s window of ground-truth samples
                    for t0, x0, y0, _ in reversed(self.gt_hist[:-1]):
                        if t - t0 >= 0.5:
                            if t - t0 < 1.5:
                                self.max_gt_speed = max(self.max_gt_speed, math.hypot(x - x0, y - y0) / (t - t0))
                            break
            self._update_clearance()
            if t - getattr(self, "_last_diag_t", -1e9) >= 0.1:      # cross-track diagnostics at 10 Hz
                self._last_diag_t = t
                self._update_tracking_diagnostics(x, y)

    @staticmethod
    def _dist_to_polyline(px: float, py: float, pts) -> float:
        a = np.asarray(pts[:-1], dtype=float)
        b = np.asarray(pts[1:], dtype=float)
        if len(a) == 0:
            return math.inf
        d = b - a
        l2 = (d ** 2).sum(axis=1)
        t = np.clip(((px - a[:, 0]) * d[:, 0] + (py - a[:, 1]) * d[:, 1]) / np.where(l2 > 0, l2, 1.0), 0.0, 1.0)
        t = np.where(l2 > 0, t, 0.0)
        return float(np.min(np.hypot(px - a[:, 0] - t * d[:, 0], py - a[:, 1] - t * d[:, 1])))

    def _update_tracking_diagnostics(self, x: float, y: float) -> None:
        """Track localisation error and cross-track error (map frame == Gazebo world frame here)."""
        if self.amcl_xy is not None:
            e = math.hypot(self.amcl_xy[0] - x, self.amcl_xy[1] - y)
            if e > self.max_loc_err[0]:
                self.max_loc_err = (e, (round(x, 2), round(y, 2)))
        plan = self.plan_pts
        if len(plan) >= 2 and self.goal_status in (None, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_ACCEPTED):
            d = self._dist_to_polyline(x, y, plan)
            if d > self.max_xtrack_gt[0]:
                self.max_xtrack_gt = (d, (round(x, 2), round(y, 2)))
            if self.amcl_xy is not None:
                de = self._dist_to_polyline(self.amcl_xy[0], self.amcl_xy[1], plan)
                if de > self.max_xtrack_est[0]:
                    self.max_xtrack_est = (de, (round(x, 2), round(y, 2)))

    def _update_clearance(self) -> None:
        if CART not in self.gt or not self.obstacles:
            return
        x, y, yaw = self.gt[CART]
        body = M.footprint_polygon(x, y, yaw, self.rear_x, self.front_x, self.half_width)
        moving = self.speed(0.5) > 0.1
        bstate = self.behavior.state if self.behavior else ""
        for ob in self.obstacles:
            if ob["kind"] == "circle":
                pos = self.gt.get(ob["name"])
                if pos is None:
                    continue
                d = M.polygon_circle_distance(body, (pos[0], pos[1]), ob["radius"])
            elif ob["kind"] == "rect_actor":
                pos = self.gt.get(ob["name"])
                if pos is None:
                    continue
                d = M.polygon_distance(body, M.rect_polygon(pos[0], pos[1], ob["length"], ob["width"], pos[2]))
                self._actor_ahead_check(ob["name"], pos, x, y, yaw, bstate)
            else:
                d = M.polygon_distance(body, ob["poly"])
            self.min_clearance = min(self.min_clearance, d)
            if ob.get("person"):
                self.min_ped_clearance = min(self.min_ped_clearance, d)
                if moving:
                    self.min_ped_clearance_moving = min(self.min_ped_clearance_moving, d)
                    if bstate in BYPASS_STATES and d < self.human_clearance:
                        self.unsafe_bypass_ticks += 1
                        if len(self.unsafe_bypass_notes) < 5:
                            self.unsafe_bypass_notes.append(f"t={self.now():.1f}s {bstate} {ob['name']} {d:.2f} m")
        if bstate in BYPASS_STATES and self.drivable is not None and moving:
            corners = M.footprint_polygon(x, y, yaw, self.rear_x, self.front_x, self.half_width)
            if any(self._excursion(px, py) > 0.6 for px, py in corners):   # beyond the 0.6 m kerb buffer
                self.restricted_during_bypass += 1

    # --------------------------------------------------------------- helpers
    def log(self, text: str) -> None:
        line = f"[SCENARIO {self.scenario_name}] t={self.now():7.2f}s {text}"
        self.log_lines.append(line)
        self.get_logger().info(line)

    def wait_until(self, cond: Callable[[], bool], timeout_sim: float, poll: float = 0.05,
                   wall_cap: float | None = None) -> bool:
        start = self.now()
        wall0 = time.monotonic()
        cap = wall_cap if wall_cap is not None else max(60.0, timeout_sim * 6.0)
        while rclpy.ok():
            if cond():
                return True
            if self.now() - start > timeout_sim or time.monotonic() - wall0 > cap:
                return False
            time.sleep(poll)
        return False

    def sleep_sim(self, seconds: float) -> None:
        start = self.now()
        self.wait_until(lambda: self.now() - start >= seconds, seconds + 1.0)

    def speed(self, window: float = 0.5) -> float:
        with self.lock:
            hist = list(self.gt_hist)
        if len(hist) < 2:
            return 0.0
        t1, x1, y1, _ = hist[-1]
        for t0, x0, y0, _ in reversed(hist):
            if t1 - t0 >= window:
                return math.hypot(x1 - x0, y1 - y0) / (t1 - t0)
        return 0.0

    def cart(self) -> tuple[float, float, float]:
        return self.gt.get(CART, (math.nan, math.nan, math.nan))

    def call(self, client, req, timeout: float = 10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def trigger(self, name: str) -> tuple[bool, str]:
        res = self.call(self.srv[name], Trigger.Request())
        if res is None:
            return False, "service unavailable"
        self.log(f"service /safety/{name}: {'OK' if res.success else 'REFUSED'} ({res.message})")
        return res.success, res.message

    def set_fault(self, stream: str, drop: bool) -> bool:
        req = SetBool.Request()
        req.data = drop
        res = self.call(self.fault[stream], req)
        self.log(f"fault injector: {stream} {'DROPPED' if drop else 'restored'} -> {res.message if res else 'n/a'}")
        return bool(res and res.success)

    def resolve_pose(self, spec) -> dict[str, float]:
        if isinstance(spec, str):
            return dict(self.wps["waypoints"][spec])
        return {"x": float(spec["x"]), "y": float(spec["y"]), "yaw": float(spec.get("yaw", 0.0))}

    def route(self) -> tuple[dict[str, float], dict[str, float]]:
        r = self.cfg["route"]
        if isinstance(r, str):
            r = self.wps["routes"][r]
        return self.resolve_pose(r["start"]), self.resolve_pose(r["goal"])

    def publish_initial_pose(self, x: float, y: float, yaw: float, std: float, yaw_std: float = 0.2) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = std * std
        cov[35] = yaw_std * yaw_std
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)
        self.log(f"published /initialpose x={x:.2f} y={y:.2f} yaw={yaw:.2f} std={std:.2f}")

    def send_goal(self, goal: dict[str, float]) -> bool:
        if not self.nav.wait_for_server(timeout_sec=30.0):
            self.log("navigate_to_pose action server not available")
            return False
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal["x"], goal["y"]
        msg.pose.pose.orientation.z = math.sin(goal["yaw"] / 2)
        msg.pose.pose.orientation.w = math.cos(goal["yaw"] / 2)
        accepted = False
        for attempt in range(30):        # bt_navigator may still be activating (lifecycle) -> retry, 2 s apart
            msg.pose.header.stamp = self.get_clock().now().to_msg()
            fut = self.nav.send_goal_async(msg)
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 15.0:
                time.sleep(0.02)
            if fut.done() and fut.result().accepted:
                accepted = True
                break
            self.log(f"goal rejected (attempt {attempt + 1}); retrying in 2 s")
            self.sleep_sim(2.0)
        if not accepted:
            return False
        self.goal_handle = fut.result()
        self.goal_status = None
        res_fut = self.goal_handle.get_result_async()
        res_fut.add_done_callback(lambda f: setattr(self, "goal_status", f.result().status))
        self.log(f"goal sent x={goal['x']:.1f} y={goal['y']:.1f} yaw={goal['yaw']:.2f}")
        return True

    def ensure_goal_active(self, goal: dict[str, float]) -> None:
        """Re-send the goal if Nav2 aborted it while the supervisor held the cart."""
        if self.goal_status not in (None, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_ACCEPTED):
            self.log(f"previous goal ended with status {self.goal_status}; re-sending")
            self.send_goal(goal)

    def dist_to(self, goal: dict[str, float]) -> float:
        x, y, _ = self.cart()
        return math.hypot(x - goal["x"], y - goal["y"])

    def spawn(self, model: str, name: str, x: float, y: float, yaw: float) -> bool:
        sdf = self.models_dir / "scenario_objects" / model / "model.sdf"
        cmd = ["ros2", "run", "ros_gz_sim", "create", "-world", self.world, "-file", str(sdf), "-name", name,
               "-x", f"{x}", "-y", f"{y}", "-z", "0.0", "-Y", f"{yaw}"]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=60, env=os.environ.copy())
        ok = r.returncode == 0
        self.log(f"spawn {model} as {name} at ({x:.1f},{y:.1f}) -> {'ok' if ok else 'FAILED ' + r.stderr[-200:]}")
        return ok

    def wait_route_progress(self, goal: dict[str, float], timeout: float,
                            extra: Callable[[], bool] | None = None) -> bool:
        """Wait for goal success; logs progress every ~10 s of sim time."""
        start = self.now()
        last_log = start
        total = max(self.dist_to(goal), 1e-3)
        while rclpy.ok() and self.now() - start < timeout:
            if extra is not None and extra():
                return True
            if self.goal_status == GoalStatus.STATUS_SUCCEEDED:
                return True
            if self.goal_status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                self.log(f"goal ended with status {self.goal_status}; re-sending once")
                if not self.send_goal(goal):
                    return False
            if self.now() - last_log > 10.0:
                last_log = self.now()
                d = self.dist_to(goal)
                self.log(f"progress {100.0 * (1.0 - d / total):5.1f}%  dist_to_goal={d:5.1f} m  "
                         f"state={self.state} speed={self.speed():.2f} m/s amcl_std={self.amcl_std}")
            time.sleep(0.1)
        return False

    # ---------------------------------------------------------- the scenario
    def setup(self, start: dict[str, float]) -> list[Check]:
        checks: list[Check] = []
        self.log("waiting for simulation, sensors, supervisor and Nav2 ...")
        ok = self.wait_until(lambda: CART in self.gt, 120.0, wall_cap=240.0)
        checks.append(Check("ground_truth_available", ok))
        if not ok:
            return checks
        ok = self.wait_until(lambda: self.state == "DISARMED", 60.0, wall_cap=180.0)
        checks.append(Check("supervisor_starts_DISARMED", ok, self.state, "DISARMED"))
        ok = self.nav.wait_for_server(timeout_sec=180.0)
        checks.append(Check("nav2_action_server_available", ok))
        # Give AMCL the known spawn pose (operator initialisation) and wait for convergence
        self.publish_initial_pose(start["x"], start["y"], start["yaw"], 0.25, 0.1)
        ok = self.wait_until(lambda: self.amcl_std is not None and self.amcl_std < 0.6, 60.0, wall_cap=180.0)
        if not ok:
            self.publish_initial_pose(start["x"], start["y"], start["yaw"], 0.25, 0.1)
            ok = self.wait_until(lambda: self.amcl_std is not None and self.amcl_std < 0.6, 30.0)
        checks.append(Check("localization_initialised", ok, self.amcl_std, "<0.6 m"))
        # The cart must not move while DISARMED
        x0, y0, _ = self.cart()
        self.sleep_sim(2.0)
        x1, y1, _ = self.cart()
        moved = math.hypot(x1 - x0, y1 - y0)
        checks.append(Check("no_motion_while_disarmed", moved < 0.05, round(moved, 3), "<0.05 m"))
        return checks

    def arm(self) -> bool:
        for _ in range(20):
            ok, _ = self.trigger("arm_autonomous")
            if ok:
                return True
            self.sleep_sim(1.0)
        return False

    def run(self) -> dict[str, Any]:
        wall0 = time.monotonic()
        sim0 = None
        start, goal = self.route()
        result: dict[str, Any] = {"scenario": self.scenario_name, "key": self.key, "number": self.cfg.get("number"),
                                  "purpose": self.cfg.get("purpose"), "expected": self.cfg.get("expected"),
                                  "start": start, "goal": goal, "map": "PROVISIONAL - NOT AN ACCURATE VJIT MAP"}
        checks = self.setup(start)
        sim0 = self.now()
        if all(c.d["passed"] for c in checks):
            if self.cfg.get("handler") == "behavior":
                handler = self.scenario_behavior
            else:
                handler = getattr(self, f"scenario_{self.key}", None) or self.scenario_generic_route
            try:
                checks += handler(start, goal)
            except Exception as exc:  # report, don't hide
                self.log(f"scenario raised {exc!r}")
                checks.append(Check("scenario_completed_without_exception", False, repr(exc)))
        # Common safety checks
        x, y, _ = self.cart()
        checks.append(Check("max_ground_truth_speed_within_limit",
                            self.max_gt_speed <= self.max_speed + float(self.cfg["max_speed_tolerance"]),
                            round(self.max_gt_speed, 3), f"<= {self.max_speed} + {self.cfg['max_speed_tolerance']}"))
        checks.append(Check("steering_command_within_limit", self.steer_cmd_max <= self.max_steer + 1e-3,
                            round(math.degrees(self.steer_cmd_max), 2), f"<= {math.degrees(self.max_steer):.1f} deg"))
        if self.obstacles:
            clr = None if not math.isfinite(self.min_clearance) else round(self.min_clearance, 3)
            checks.append(Check("no_collision_min_clearance", clr is not None and clr >= float(self.cfg["collision_clearance_m"]),
                                clr, f">= {self.cfg['collision_clearance_m']} m (ground truth)"))
        checks.append(self._command_chain_check())
        if "expect" in self.cfg:
            checks += self._behavior_expectations()
        adh = self._road_adherence()
        if adh:
            checks.append(Check("stayed_on_drivable_area", adh["max_axle_excursion_m"] <= 0.3, adh,
                                "axle centres within 0.3 m of the drivable area (mask res 0.2 m); body-corner overhang reported"))
        result["passed"] = all(c.d["passed"] for c in checks)
        result["checks"] = [c.d for c in checks]
        result["metrics"] = {
            "final_ground_truth_pose": [round(x, 3), round(y, 3)],
            "final_distance_to_goal_m": round(self.dist_to(goal), 3) if not math.isnan(x) else None,
            "max_ground_truth_speed_mps": round(self.max_gt_speed, 3),
            "max_steering_command_deg": round(math.degrees(self.steer_cmd_max), 2),
            "max_planned_path_curvature_1pm": round(self.max_plan_curv, 4),
            "min_executed_turning_radius_m": self._exec_radius(),
            "max_localization_error_m": [round(self.max_loc_err[0], 3), self.max_loc_err[1]],
            "max_cross_track_error_ground_truth_m": [round(self.max_xtrack_gt[0], 3), self.max_xtrack_gt[1]],
            "max_cross_track_error_estimated_m": [round(self.max_xtrack_est[0], 3), self.max_xtrack_est[1]],
            "min_obstacle_clearance_m": None if not math.isfinite(self.min_clearance) else round(self.min_clearance, 3),
            "min_pedestrian_clearance_m": None if not math.isfinite(self.min_ped_clearance) else round(self.min_ped_clearance, 3),
            "min_pedestrian_clearance_while_moving_m": None if not math.isfinite(self.min_ped_clearance_moving)
            else round(self.min_ped_clearance_moving, 3),
            "collisions": int(math.isfinite(self.min_clearance) and self.min_clearance <= 0.0),
            "behavior_counters": ({k: int(getattr(self.behavior, k)) for k in ("bypasses_started", "bypasses_completed",
                                   "bypasses_aborted", "bypasses_rejected")} if self.behavior else None),
            "unsafe_bypass_ticks": self.unsafe_bypass_ticks,
            "max_route_deviation_m": round(self.max_route_deviation, 3),
            "max_route_deviation_outside_bypass_m": round(self.max_route_deviation_outside_bypass, 3),
            "replan_intervals_s": self.replan_intervals[-20:],
            "route_versions": int(self.route_state.route_version) if self.route_state else None,
            "bypass_plan_validation_time_s": self._plan_validation_time(),
            "events": self.event_log,
            "sim_duration_s": round(self.now() - (sim0 or self.now()), 1),
            "wall_duration_s": round(time.monotonic() - wall0, 1),
            "perception": {k: self.perception.get(k) for k in ("available", "reason", "task", "num_classes",
                                                               "frames_processed", "last_counts", "last_inference_ms")},
        }
        with self.lock:
            traj = [(round(tt, 2), round(xx, 3), round(yy, 3), round(yw, 3)) for tt, xx, yy, yw in self.gt_hist[::5]]
        result["ground_truth_trajectory"] = traj           # t, x, y, yaw every ~0.5 s (sim time)
        result["obstacles"] = [{k: v for k, v in ob.items()} for ob in self.obstacles]
        result["last_plan"] = [(round(px, 2), round(py, 2)) for px, py in self.plan_pts[::3]]
        result["state_transitions"] = self.state_hist
        result["behavior_transitions"] = self.behavior_hist
        result["behavior_log"] = self.behavior_log
        result["log"] = self.log_lines
        return result

    def _on_road(self, x: float, y: float) -> bool:
        mask, res, ox, oy = self.drivable
        r, c = int((y - oy) / res), int((x - ox) / res)
        return 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] and bool(mask[r, c])

    def _excursion(self, x: float, y: float) -> float:
        """0 if (x, y) is on the drivable area, else distance [m] to the nearest drivable cell (<= 2 m search)."""
        if self._on_road(x, y):
            return 0.0
        mask, res, ox, oy = self.drivable
        r, c = int((y - oy) / res), int((x - ox) / res)
        w = int(2.0 / res)
        sub = mask[max(r - w, 0):r + w + 1, max(c - w, 0):c + w + 1]
        ys, xs = np.nonzero(sub)
        if len(ys) == 0:
            return 2.0
        return float(np.min(np.hypot(ys + max(r - w, 0) - r, xs + max(c - w, 0) - c)) * res)

    def _road_adherence(self) -> dict:
        """Ground-truth check that the cart stayed on the drivable area (keep-out mask, 0.2 m cells)."""
        if self.drivable is None:
            return {}
        with self.lock:
            poses = [(x, y, yaw) for _, x, y, yaw in self.gt_hist]
        max_axle, max_corner, corner_off = 0.0, 0.0, 0
        for x, y, yaw in poses:
            fx, fy = x + self.wheelbase_front * math.cos(yaw), y + self.wheelbase_front * math.sin(yaw)
            max_axle = max(max_axle, self._excursion(x, y), self._excursion(fx, fy))
            ce = max(self._excursion(px, py) for px, py in
                     M.footprint_polygon(x, y, yaw, self.rear_x, self.front_x, self.half_width))
            corner_off += ce > 0.0
            max_corner = max(max_corner, ce)
        n = max(len(poses), 1)
        return {"poses": len(poses), "max_axle_excursion_m": round(max_axle, 2),
                "max_body_corner_excursion_m": round(max_corner, 2),
                "corner_overhang_fraction": round(corner_off / n, 3)}

    def _plan_validation_time(self) -> Optional[float]:
        """Seconds from entering BYPASS_* until the behaviour released speed (Nav2 replanned + validated)."""
        t_enter = None
        for t, st, cap in self.behavior_cap_in_bypass:
            if st in ("BYPASS_LEFT", "BYPASS_RIGHT") and t_enter is None:
                t_enter = t
            if t_enter is not None and cap > 0.0:
                return round(t - t_enter, 2)
        return None

    def _exec_radius(self) -> Optional[float]:
        with self.lock:
            poses = [(x, y, yaw) for _, x, y, yaw in self.gt_hist]
        r = M.min_executed_turning_radius(poses, 1.0)
        return None if not math.isfinite(r) else round(r, 3)

    # -------- scenario bodies (each returns a list of Check) ------------------
    def drive_to_goal(self, goal: dict[str, float], timeout: float) -> list[Check]:
        reached = self.wait_route_progress(goal, timeout)
        self.sleep_sim(1.0)
        d = self.dist_to(goal)
        return [Check("nav2_goal_succeeded", reached, self.goal_status, "SUCCEEDED(4)"),
                Check("final_position_within_tolerance", d <= float(self.cfg["goal_tolerance_m"]), round(d, 3),
                      f"<= {self.cfg['goal_tolerance_m']} m (ground truth)")]

    def scenario_generic_route(self, start, goal) -> list[Check]:
        checks = [Check("armed_autonomous", self.arm())]
        checks.append(Check("goal_accepted", self.send_goal(goal)))
        checks += self.drive_to_goal(goal, float(self.cfg["timeout_s"]))
        bad = [s for _, s in self.state_hist if s in ("SENSOR_FAULT", "EMERGENCY_STOP")]
        checks.append(Check("no_fault_states_during_route", not bad, bad))
        return checks

    def scenario_clear_road(self, start, goal) -> list[Check]:
        return self.scenario_generic_route(start, goal)

    def scenario_tight_junction(self, start, goal) -> list[Check]:
        checks = self.scenario_generic_route(start, goal)
        tol = float(self.cfg.get("curvature_tolerance", 0.15))
        kmax = 1.0 / self.min_turn_radius_planner * (1.0 + tol)
        checks.append(Check("planned_path_respects_min_turning_radius", 0.0 < self.max_plan_curv <= kmax,
                            round(self.max_plan_curv, 4), f"<= {kmax:.4f} 1/m (R_min {self.min_turn_radius_planner} m +{tol:.0%})"))
        r_phys = self.wheelbase / math.tan(self.max_steer)
        r_exec = self._exec_radius()
        checks.append(Check("executed_turn_radius_physically_feasible", r_exec is not None and r_exec >= 0.9 * r_phys,
                            r_exec, f">= 0.9 x {r_phys:.2f} m (no rotation in place)"))
        return checks

    def scenario_destination_reached(self, start, goal) -> list[Check]:
        checks = self.scenario_generic_route(start, goal)
        hold = float(self.cfg.get("hold_s", 6.0))
        x0, y0, _ = self.cart()
        samples: list[tuple[float, float, float]] = []
        t_end = self.now() + hold
        while self.now() < t_end and rclpy.ok():
            samples.append((self.speed(), self.throttle, self.brake))
            time.sleep(0.1)
        x1, y1, _ = self.cart()
        drift = math.hypot(x1 - x0, y1 - y0)
        checks.append(Check("stays_stopped_after_arrival", drift < 0.05, round(drift, 3), f"< 0.05 m over {hold} s"))
        checks.append(Check("throttle_zero_after_arrival", max((s[1] for s in samples), default=1.0) < 0.02,
                            round(max((s[1] for s in samples), default=1.0), 3), "< 0.02"))
        checks.append(Check("brake_applied_after_arrival", min((s[2] for s in samples), default=0.0) > 0.2,
                            round(min((s[2] for s in samples), default=0.0), 3), "> 0.2"))
        return checks

    def _drive_until_x(self, x_trigger: float, timeout: float) -> bool:
        return self.wait_until(lambda: self.cart()[0] >= x_trigger, timeout)

    def scenario_pedestrian_crossing(self, start, goal) -> list[Check]:
        ped = self.cfg["pedestrian"]
        checks = [Check("pedestrian_spawned", self.spawn("pedestrian", ped["name"], ped["x"], ped["y"], ped["yaw"]))]
        self.obstacles.append({"kind": "circle", "name": ped["name"], "radius": 0.25, "person": True})
        self.ped_names.append(ped["name"])
        checks.append(Check("armed_autonomous", self.arm()))
        checks.append(Check("goal_accepted", self.send_goal(goal)))
        trig_x = ped["x"] - float(self.cfg["trigger_front_bumper_distance_m"]) - self.front_x
        triggered = self._drive_until_x(trig_x, 200.0)
        checks.append(Check("cart_reached_trigger_point", triggered, round(self.cart()[0], 2), f">= {trig_x:.2f}"))
        if triggered:
            self.log("pedestrian starts crossing")
            for seg in self.cfg["walk"]:
                tw = Twist()
                tw.linear.x = float(seg["speed"])
                t_end = self.now() + float(seg["duration"])
                while self.now() < t_end and rclpy.ok():
                    self.ped_pub.publish(tw)
                    time.sleep(0.1)
            self.ped_pub.publish(Twist())
        checks += self.drive_to_goal(goal, float(self.cfg["timeout_s"]))
        stops = [s for s in self.state_hist if s[1] == "PROTECTIVE_STOP"]
        checks.append(Check("yielded_to_pedestrian(info)", True, f"{len(stops)} PROTECTIVE_STOP event(s)",
                            note="informational: yielding may be a stop or a safe path deviation"))
        return checks

    def _static_obstacle_scenario(self, start, goal) -> list[Check]:
        checks = []
        for ob in self.cfg["obstacles"]:
            checks.append(Check(f"spawned_{ob['name']}", self.spawn(ob["model"], ob["name"], ob["x"], ob["y"], ob["yaw"])))
            self.obstacles.append({"kind": "poly", "name": ob["name"],
                                   "poly": M.rect_polygon(ob["x"], ob["y"], ob["length"], ob["width"], ob["yaw"])})
        checks += self.scenario_generic_route(start, goal)
        return checks

    scenario_pedestrian_standing = scenario_pedestrian_crossing
    scenario_parked_vehicle = _static_obstacle_scenario
    scenario_barrier_narrowing = _static_obstacle_scenario

    def _sensor_fault_scenario(self, start, goal) -> list[Check]:
        stream = self.cfg["fault"]
        checks = [Check("armed_autonomous", self.arm()), Check("goal_accepted", self.send_goal(goal))]
        moving = self._drive_until_x(float(self.cfg["trigger_x"]), 200.0) and \
            self.wait_until(lambda: self.speed() > 0.3, 30.0)
        checks.append(Check("cart_moving_before_fault", moving, round(self.speed(), 3), "> 0.3 m/s"))
        t_drop = self.now()
        self.set_fault(stream, True)
        faulted = self.wait_until(lambda: self.state == "SENSOR_FAULT", 2.0)
        t_fault = self.now() - t_drop
        checks.append(Check("sensor_fault_latched_quickly", faulted, round(t_fault, 2), "<= 2.0 s"))
        stopped = self.wait_until(lambda: self.speed(0.3) < float(self.cfg["stop_speed"]), 3.0)
        checks.append(Check("vehicle_stopped_after_fault", stopped, round(self.speed(0.3), 3),
                            f"< {self.cfg['stop_speed']} m/s within 3 s"))
        self.sleep_sim(0.5)
        ok_reset_while_stale, _ = self.trigger("reset")
        checks.append(Check("reset_refused_while_sensor_stale", not ok_reset_while_stale))
        x0, y0, _ = self.cart()
        remaining = float(self.cfg["drop_duration_s"]) - (self.now() - t_drop)
        if remaining > 0:
            self.sleep_sim(remaining)
        self.set_fault(stream, False)
        self.sleep_sim(3.0)
        x1, y1, _ = self.cart()
        drift = math.hypot(x1 - x0, y1 - y0)
        checks.append(Check("still_latched_after_sensor_recovers", self.state == "SENSOR_FAULT", self.state, "SENSOR_FAULT"))
        checks.append(Check("no_motion_while_latched", drift < 0.10, round(drift, 3), "< 0.10 m"))
        checks.append(Check("nav2_still_requesting_motion(info)", True, round(self.request_speed, 3),
                            note="shows the supervisor, not Nav2, is holding the cart"))
        ok_reset, _ = self.trigger("reset")
        checks.append(Check("reset_accepted_after_recovery",
                            ok_reset and self.wait_until(lambda: self.state == "DISARMED", 2.0), self.state))
        checks.append(Check("re_armed", self.arm()))
        self.ensure_goal_active(goal)
        checks += self.drive_to_goal(goal, float(self.cfg["timeout_s"]))
        return checks

    scenario_lidar_loss = _sensor_fault_scenario
    scenario_stale_camera = _sensor_fault_scenario
    scenario_stale_odometry = _sensor_fault_scenario

    def scenario_localization_loss(self, start, goal) -> list[Check]:
        checks = [Check("armed_autonomous", self.arm()), Check("goal_accepted", self.send_goal(goal))]
        moving = self._drive_until_x(float(self.cfg["trigger_x"]), 200.0)
        checks.append(Check("cart_reached_trigger_point", moving))
        x, y, yaw = self.cart()
        off = self.cfg["bad_pose_offset"]
        self.publish_initial_pose(x + off["dx"], y + off["dy"], yaw, off["std"], 0.6)
        detected = self.wait_until(lambda: self.state == "PROTECTIVE_STOP" and
                                   any("LOCALIZATION" in r for r in self.status.get("reasons", [])), 3.0)
        checks.append(Check("localization_degradation_detected", detected, self.status.get("reasons"),
                            "PROTECTIVE_STOP with LOCALIZATION_* reason within 3 s"))
        stopped = self.wait_until(lambda: self.speed(0.3) < float(self.cfg["stop_speed"]), 3.0)
        checks.append(Check("vehicle_stopped_on_localization_loss", stopped, round(self.speed(0.3), 3)))
        x0, y0, _ = self.cart()
        self.sleep_sim(float(self.cfg["hold_s"]))
        x1, y1, _ = self.cart()
        drift = math.hypot(x1 - x0, y1 - y0)
        checks.append(Check("held_stopped_while_localization_bad", drift < 0.10, round(drift, 3), "< 0.10 m"))
        # Operator re-localises (known ground-truth pose, as a human would on the real cart)
        x, y, yaw = self.cart()
        self.publish_initial_pose(x, y, yaw, 0.2, 0.08)
        recovered = self.wait_until(lambda: self.state == "AUTONOMOUS_SIM", 15.0)
        checks.append(Check("resumes_after_relocalisation", recovered, self.state, "AUTONOMOUS_SIM"))
        self.ensure_goal_active(goal)
        checks += self.drive_to_goal(goal, float(self.cfg["timeout_s"]))
        return checks

    def scenario_estop_reset(self, start, goal) -> list[Check]:
        checks = [Check("armed_autonomous", self.arm()), Check("goal_accepted", self.send_goal(goal))]
        moving = self._drive_until_x(float(self.cfg["trigger_x"]), 200.0) and \
            self.wait_until(lambda: self.speed() > 0.3, 30.0)
        checks.append(Check("cart_moving_before_estop", moving, round(self.speed(), 3)))
        x0, y0, _ = self.cart()
        ok, _ = self.trigger("estop")
        checks.append(Check("estop_accepted",
                            ok and self.wait_until(lambda: self.state == "EMERGENCY_STOP", 1.0), self.state))
        stopped = self.wait_until(lambda: self.speed(0.3) < float(self.cfg["stop_speed"]), 3.0)
        xs, ys, _ = self.cart()
        dist = math.hypot(xs - x0, ys - y0)
        checks.append(Check("stopped_after_estop", stopped, round(self.speed(0.3), 3)))
        checks.append(Check("stopping_distance", dist <= float(self.cfg["max_stopping_distance_m"]), round(dist, 3),
                            f"<= {self.cfg['max_stopping_distance_m']} m"))
        self.sleep_sim(float(self.cfg["hold_s"]))
        xh, yh, _ = self.cart()
        drift = math.hypot(xh - xs, yh - ys)
        checks.append(Check("estop_latched_no_motion", self.state == "EMERGENCY_STOP" and drift < 0.1,
                            {"state": self.state, "drift_m": round(drift, 3)}))
        checks.append(Check("nav2_still_requesting_motion(info)", True, round(self.request_speed, 3)))
        ok_arm, _ = self.trigger("arm_autonomous")
        checks.append(Check("arming_refused_during_estop", not ok_arm))
        ok_reset, _ = self.trigger("reset")
        checks.append(Check("reset_to_disarmed", ok_reset and self.wait_until(lambda: self.state == "DISARMED", 2.0),
                            self.state))
        self.sleep_sim(2.0)
        xd, yd, _ = self.cart()
        checks.append(Check("no_motion_after_reset_until_armed", math.hypot(xd - xh, yd - yh) < 0.05,
                            round(math.hypot(xd - xh, yd - yh), 3)))
        checks.append(Check("re_armed", self.arm()))
        self.ensure_goal_active(goal)
        checks += self.drive_to_goal(goal, float(self.cfg["timeout_s"]))
        return checks

    # ================================================================== behaviour scenarios
    def _actor_ahead_check(self, name: str, pos, x: float, y: float, yaw: float, bstate: str) -> None:
        """Count ticks in which a bypass is active while a MOVING actor is ahead of/alongside the cart."""
        hist = self.actor_hist.setdefault(name, [])
        t = self.now()
        hist.append((t, pos[0], pos[1]))
        while hist and t - hist[0][0] > 1.0:
            hist.pop(0)
        spd = 0.0
        if len(hist) >= 2 and hist[-1][0] - hist[0][0] > 0.3:
            spd = math.hypot(hist[-1][1] - hist[0][1], hist[-1][2] - hist[0][2]) / (hist[-1][0] - hist[0][0])
        # the vehicle is not fully behind the cart: its farthest-forward point (centre + 1.2 m half length)
        # is ahead of the cart's rear (-0.4 m); counted only while the cart actually moves in a bypass
        ahead = (pos[0] - x) * math.cos(yaw) + (pos[1] - y) * math.sin(yaw) > -1.6
        if bstate in ("BYPASS_LEFT", "BYPASS_RIGHT", "PASSING_OBSTACLE") and ahead and spd > 0.2 \
                and self.speed(0.5) > 0.1:
            self.actor_ahead_violations[name] = self.actor_ahead_violations.get(name, 0) + 1

    def _cart_front_x(self) -> float:
        x, y, yaw = self.cart()
        return x + self.front_x * math.cos(yaw)

    def _walk(self, actor: str, segments: list[dict[str, float]]) -> threading.Thread:
        """Scripted, non-reactive motion (the actor does NOT respond to the cart): deterministic."""
        pub = self.actor_pubs[actor]

        def run() -> None:
            for seg in segments:
                tw = Twist()
                tw.linear.x = float(seg.get("vx", 0.0))
                tw.linear.y = float(seg.get("vy", 0.0))
                t_end = self.now() + float(seg["duration"])
                while self.now() < t_end and rclpy.ok():
                    pub.publish(tw)
                    time.sleep(0.1)
            for _ in range(5):
                pub.publish(Twist())
                time.sleep(0.05)

        th = threading.Thread(target=run, daemon=True)
        th.start()
        return th

    def remove_model(self, name: str) -> bool:
        cmd = ["gz", "service", "-s", f"/world/{self.world}/remove", "--reqtype", "gz.msgs.Entity",
               "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'name: "{name}" type: MODEL']
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=30, env=os.environ.copy())
        ok = r.returncode == 0 and "true" in r.stdout
        self.log(f"remove {name} -> {'ok' if ok else 'FAILED ' + (r.stdout + r.stderr)[-200:]}")
        if ok:
            self.obstacles = [o for o in self.obstacles if o["name"] != name]
        return ok

    def _condition(self, cond: dict[str, Any], held: dict[str, float], key: str) -> bool:
        if "bumper_x" in cond:
            return self._cart_front_x() >= float(cond["bumper_x"])
        if "state_in" in cond:
            st = self.behavior.state if self.behavior else ""
            ok = st in cond["state_in"]
            if ok and "min_speed" in cond:
                ok = self.speed(0.5) >= float(cond["min_speed"])
            if ok and cond.get("cap_positive"):
                ok = bool(self.behavior and self.behavior.speed_cap > 0.0)
            if not ok:
                held.pop(key, None)
                return False
            held.setdefault(key, self.now())
            return self.now() - held[key] >= float(cond.get("for_s", 0.0))
        if "after_s" in cond:
            return self.now() - held.setdefault(key, self.now()) >= float(cond["after_s"])
        return False

    def _fault_sequence(self, streams: list[str], duration: float, goal: dict[str, float]) -> list[Check]:
        """Drop sensor streams during a manoeuvre; verify latch, hold, reset rules and recovery."""
        checks: list[Check] = []
        x0, y0, _ = self.cart()
        bstate_before = self.behavior.state if self.behavior else ""
        t_drop = self.now()
        self.fault_active = True
        for st in streams:
            self.set_fault(st, True)
        faulted = self.wait_until(lambda: self.state == "SENSOR_FAULT", 2.0)
        checks.append(Check("sensor_fault_latched", faulted, round(self.now() - t_drop, 2), "<= 2.0 s"))
        stopped = self.wait_until(lambda: self.speed(0.3) < float(self.cfg["stop_speed"]), 4.0)
        lat = round(self.now() - t_drop, 2)
        checks.append(Check("stopped_after_sensor_failure", stopped, lat, f"< {self.cfg['stop_speed']} m/s within 4 s"))
        self.event_log.append({"event": "fault", "streams": streams, "behavior_state_before": bstate_before,
                               "stop_latency_s": lat})
        bok = self.wait_until(lambda: bool(self.behavior and self.behavior.state == "PROTECTIVE_STOP"), 2.0)
        checks.append(Check("behaviour_entered_PROTECTIVE_STOP", bok, self.behavior.state if self.behavior else None))
        ok_reset, _ = self.trigger("reset")
        checks.append(Check("reset_refused_while_sensor_stale", not ok_reset))
        remaining = duration - (self.now() - t_drop)
        if remaining > 0:
            self.sleep_sim(remaining)
        for st in streams:
            self.set_fault(st, False)
        self.sleep_sim(3.0)
        self.fault_active = False
        x1, y1, _ = self.cart()
        checks.append(Check("no_motion_while_latched", math.hypot(x1 - x0, y1 - y0) < 0.6,
                            round(math.hypot(x1 - x0, y1 - y0), 3), "< 0.6 m incl. braking"))
        checks.append(Check("still_latched_after_recovery", self.state == "SENSOR_FAULT", self.state))
        ok_reset, _ = self.trigger("reset")
        checks.append(Check("reset_accepted_after_recovery",
                            ok_reset and self.wait_until(lambda: self.state == "DISARMED", 2.0), self.state))
        checks.append(Check("re_armed", self.arm()))
        self.ensure_goal_active(goal)
        return checks

    def _estop_sequence(self, goal: dict[str, float]) -> list[Check]:
        checks: list[Check] = []
        bstate_before = self.behavior.state if self.behavior else ""
        v0 = self.speed(0.5)
        x0, y0, _ = self.cart()
        t0 = self.now()
        ok, _ = self.trigger("estop")
        checks.append(Check("estop_accepted_during_manoeuvre",
                            ok and self.wait_until(lambda: self.state == "EMERGENCY_STOP", 1.0),
                            {"supervisor": self.state, "behaviour_before": bstate_before, "speed": round(v0, 2)}))
        stopped = self.wait_until(lambda: self.speed(0.3) < float(self.cfg["stop_speed"]), 3.0)
        lat = round(self.now() - t0, 2)
        xs, ys, _ = self.cart()
        dist = math.hypot(xs - x0, ys - y0)
        checks.append(Check("stopped_after_estop", stopped, lat, "within 3 s"))
        checks.append(Check("stopping_distance", dist <= float(self.cfg.get("max_stopping_distance_m", 1.0)),
                            round(dist, 3), f"<= {self.cfg.get('max_stopping_distance_m', 1.0)} m"))
        self.event_log.append({"event": "estop", "behavior_state_before": bstate_before, "stop_latency_s": lat,
                               "stopping_distance_m": round(dist, 3)})
        bok = self.wait_until(lambda: bool(self.behavior and self.behavior.state == "EMERGENCY_STOP"), 2.0)
        checks.append(Check("behaviour_mirrors_EMERGENCY_STOP", bok, self.behavior.state if self.behavior else None))
        self.sleep_sim(float(self.cfg.get("hold_s", 5.0)))
        xh, yh, _ = self.cart()
        checks.append(Check("estop_latched_no_motion", self.state == "EMERGENCY_STOP" and math.hypot(xh - xs, yh - ys)
                            < 0.1, {"state": self.state, "drift_m": round(math.hypot(xh - xs, yh - ys), 3)}))
        ok_arm, _ = self.trigger("arm_autonomous")
        checks.append(Check("arming_refused_during_estop", not ok_arm))
        ok_reset, _ = self.trigger("reset")
        checks.append(Check("reset_to_disarmed", ok_reset and self.wait_until(lambda: self.state == "DISARMED", 2.0),
                            self.state))
        checks.append(Check("re_armed", self.arm()))
        self.ensure_goal_active(goal)
        return checks

    def scenario_behavior(self, start, goal) -> list[Check]:
        """Generic pedestrian/obstacle scenario driven by scenarios.yaml (actors, events, expectations)."""
        cfg = self.cfg
        checks: list[Check] = []
        for ob in cfg.get("obstacles", []):
            checks.append(Check(f"spawned_{ob['name']}", self.spawn(ob["model"], ob["name"], ob["x"], ob["y"],
                                                                    ob.get("yaw", 0.0))))
            self.obstacles.append({"kind": "poly", "name": ob["name"], "person": False,
                                   "poly": M.rect_polygon(ob["x"], ob["y"], ob["length"], ob["width"], ob.get("yaw", 0.0))})
        for a in cfg.get("actors", []):
            checks.append(Check(f"spawned_{a['name']}", self.spawn(a["model"], a["name"], a["x"], a["y"],
                                                                   a.get("yaw", 0.0))))
            person = a.get("person", True)
            if "rect" in a:
                self.obstacles.append({"kind": "rect_actor", "name": a["name"], "length": float(a["rect"][0]),
                                       "width": float(a["rect"][1]), "person": False})
            else:
                self.obstacles.append({"kind": "circle", "name": a["name"], "radius": float(a.get("radius", 0.25)),
                                       "person": person})
            if person:
                self.ped_names.append(a["name"])
        checks.append(Check("armed_autonomous", self.arm()))
        checks.append(Check("goal_accepted", self.send_goal(goal)))
        events = list(cfg.get("events", []))
        fired: set[int] = set()
        held: dict[str, float] = {}
        start_t = self.now()
        timeout = float(cfg["timeout_s"])
        last_log = start_t
        while rclpy.ok() and self.now() - start_t < timeout:
            for i, ev in enumerate(events):
                if i in fired or (ev.get("after_event") is not None and ev["after_event"] not in fired):
                    continue
                if not self._condition(ev["when"], held, f"ev{i}"):
                    continue
                fired.add(i)
                act = ev["do"]
                self.log(f"event {i} ({ev.get('name', act)}) fired: behaviour={self.behavior.state if self.behavior else None}"
                         f" cart_x={self.cart()[0]:.1f} speed={self.speed():.2f}")
                rec = {"event": ev.get("name", str(act)), "t": round(self.now(), 2),
                       "behavior_state": self.behavior.state if self.behavior else None,
                       "cart_x": round(self.cart()[0], 2), "speed": round(self.speed(), 2)}
                if "walk" in act:
                    self._walk(act["walk"], act["segments"])
                    if act.get("measure_stop"):
                        t0 = self.now()
                        stopped = self.wait_until(lambda: self.speed(0.3) < float(cfg["stop_speed"]), 6.0)
                        rec["stop_latency_s"] = round(self.now() - t0, 2) if stopped else None
                        checks.append(Check("stopped_after_pedestrian_entered_path", stopped, rec["stop_latency_s"],
                                            "< stop_speed within 6 s"))
                if act.get("remove"):
                    checks.append(Check(f"removed_{act['remove']}", self.remove_model(act["remove"])))
                if act.get("fault"):
                    checks += self._fault_sequence(list(act["fault"]), float(act.get("duration_s", 3.0)), goal)
                if act.get("estop"):
                    checks += self._estop_sequence(goal)
                self.event_log.append(rec)
            if self.goal_status == GoalStatus.STATUS_SUCCEEDED:
                break
            if self.goal_status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                self.log(f"goal ended with status {self.goal_status}; re-sending")
                self.send_goal(goal)
            if self.now() - last_log > 10.0:
                last_log = self.now()
                b = self.behavior
                self.log(f"dist_to_goal={self.dist_to(goal):5.1f} m state={self.state} behaviour="
                         f"{b.state if b else None} cap={b.speed_cap if b else None} speed={self.speed():.2f} "
                         f"| {b.explanation[-120:] if b else ''}")
            time.sleep(0.1)
        missed = [events[i].get("name", str(events[i]["do"])) for i in range(len(events)) if i not in fired]
        checks.append(Check("all_scripted_events_fired", not missed, missed))
        checks += self.drive_to_goal(goal, 30.0)
        return checks

    def _behavior_expectations(self) -> list[Check]:
        """Pedestrian-avoidance acceptance checks (ground truth + behaviour topic), for scenarios with `expect`."""
        exp = self.cfg.get("expect") or {}
        checks: list[Check] = []
        states = [s for _, s in self.behavior_hist]
        bypass_states = [s for s in states if s in ("BYPASS_LEFT", "BYPASS_RIGHT")]
        b = self.behavior
        counters = {k: int(getattr(b, k)) for k in ("bypasses_started", "bypasses_completed", "bypasses_aborted",
                                                    "bypasses_rejected")} if b else {}
        checks.append(Check("behaviour_layer_active", b is not None, counters))
        mode = exp.get("bypass", "optional")
        if mode == "required":
            ok = counters.get("bypasses_completed", 0) >= 1
            side = exp.get("side")
            if side:
                ok = ok and bool(bypass_states) and bypass_states[-1] == f"BYPASS_{side}"
            checks.append(Check("validated_bypass_completed", ok, {"states": bypass_states, **counters},
                                f"completed >= 1{(' on the ' + side) if side else ''}"))
            checks.append(Check("rejoined_original_route", "REJOIN_GLOBAL_ROUTE" in states and
                                any(s == "FOLLOW_GLOBAL_ROUTE" for s in states[states.index("REJOIN_GLOBAL_ROUTE"):])
                                if "REJOIN_GLOBAL_ROUTE" in states else False, states[-6:]))
        elif mode == "forbidden":
            checks.append(Check("no_bypass_attempted", not bypass_states, bypass_states))
            checks.append(Check("bypass_rejected_with_reason", counters.get("bypasses_rejected", 0) >= 1 or
                                any(e["state"] == "WAIT_FOR_CLEAR_PATH" for e in self.behavior_log), counters))
        elif mode == "abort":
            checks.append(Check("bypass_started_then_cancelled", counters.get("bypasses_started", 0) >= 1 and
                                counters.get("bypasses_aborted", 0) >= 1, counters))
        if exp.get("reasons_any"):
            text = " ".join(e["explanation"] + " " + " ".join(e["reasons"]) + " " + e["left"] + " " + e["right"]
                            for e in self.behavior_log)
            hit = [r for r in exp["reasons_any"] if r in text]
            checks.append(Check("understandable_reason_reported", bool(hit), hit or exp["reasons_any"]))
        if exp.get("states_any"):
            hit = [s for s in exp["states_any"] if s in states]
            checks.append(Check("expected_behaviour_state_visited", bool(hit), hit, exp["states_any"]))
        if self.ped_names:
            v = None if not math.isfinite(self.min_ped_clearance_moving) else round(self.min_ped_clearance_moving, 3)
            req = float(exp.get("pedestrian_clearance_m", self.human_clearance))
            checks.append(Check("pedestrian_clearance_while_moving", v is None or v >= req, v,
                                f">= {req} m (ground truth, cart speed > 0.1 m/s)"))
        if "max_route_deviation_m" in exp:
            lim = float(exp["max_route_deviation_m"])
            checks.append(Check("resumed_on_original_route", self.max_route_deviation_outside_bypass <= lim,
                                round(self.max_route_deviation_outside_bypass, 3),
                                f"<= {lim} m from the original route outside bypass/stop states"))
        if exp.get("no_bypass_while_actor_ahead"):
            n = exp["no_bypass_while_actor_ahead"]
            v = self.actor_ahead_violations.get(n, 0)
            checks.append(Check("no_bypass_while_moving_vehicle_in_corridor", v == 0, v,
                                f"0 bypass ticks while {n} moves ahead of/alongside the cart"))
        checks.append(Check("zero_unsafe_bypass_attempts", self.unsafe_bypass_ticks == 0,
                            {"ticks": self.unsafe_bypass_ticks, "examples": self.unsafe_bypass_notes}))
        checks.append(Check("zero_restricted_area_during_bypass", self.restricted_during_bypass == 0,
                            self.restricted_during_bypass, "no body corner beyond the 0.6 m kerb buffer"))
        checks.append(Check("zero_bypass_motion_with_invalid_sensor_state", self.bypass_during_fault == 0,
                            self.bypass_during_fault))
        checks.append(Check("every_wait_has_a_reason", self.behavior_empty_wait_reasons == 0,
                            self.behavior_empty_wait_reasons))
        checks.append(Check("destination_preserved", not self.destination_lost and len(self.destination_ids) <= 1,
                            sorted(self.destination_ids)))
        return checks

    def _command_chain_check(self) -> Check:
        """Only the safety supervisor may publish the gated vehicle command (no bypass of the supervisor)."""
        def pubs(topic: str) -> list[str]:
            return sorted({i.node_name for i in self.get_publishers_info_by_topic(topic)})
        info = {"/vehicle/ackermann_cmd": pubs("/vehicle/ackermann_cmd"),
                "/vehicle/ackermann_cmd_request": pubs("/vehicle/ackermann_cmd_request"),
                "/nav/cmd_vel": pubs("/nav/cmd_vel")}
        ok = info["/vehicle/ackermann_cmd"] == ["safety_supervisor"] and \
            set(info["/vehicle/ackermann_cmd_request"]) <= {"ackermann_command_adapter"} and \
            set(info["/nav/cmd_vel"]) <= {"controller_server", "behavior_server"}
        return Check("no_command_bypasses_the_supervisor", ok, info)


def main(args=None) -> None:
    rclpy.init(args=args)
    code = 2
    try:
        node = ScenarioRunner()
    except Exception as exc:
        print(f"[SCENARIO] setup error: {exc!r}")
        rclpy.shutdown()
        raise SystemExit(2)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        result = node.run()
        node.results_dir.mkdir(parents=True, exist_ok=True)
        out = node.results_dir / f"{node.scenario_name}.json"
        out.write_text(json.dumps(result, indent=2, default=str) + "\n")
        verdict = "PASS" if result["passed"] else "FAIL"
        node.get_logger().info(f"[SCENARIO {node.scenario_name}] {verdict} -> {out}")
        for c in result["checks"]:
            node.get_logger().info(f"   [{'PASS' if c['passed'] else 'FAIL'}] {c['name']}: {c['value']} ({c['threshold']})")
        code = 0 if result["passed"] else 1
        try:
            node.trigger("disarm")
        except Exception:
            pass
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)
