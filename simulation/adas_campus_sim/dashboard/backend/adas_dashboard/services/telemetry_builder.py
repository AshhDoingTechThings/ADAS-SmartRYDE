"""Assemble typed telemetry from the StateStore.

Rule: a live value is reported only while its stream is fresh. When a stream
is stale or missing the corresponding field is ``None`` (the stream-health
list says why). Nothing is extrapolated, defaulted or invented.
"""
from __future__ import annotations

import time
from collections.abc import Callable
from pathlib import PurePath
from typing import Any

from .. import SIMULATION_NOTICE
from ..config.interfaces import InterfaceConfig
from ..ros_converters import TERMINAL_GOAL_STATUSES
from ..ros_executor import Gateway
from ..schemas.scenarios import ScenarioRunStatus
from ..schemas.telemetry import (
    BehaviorTelemetry,
    ChecklistEntry,
    DiagnosticEntry,
    GazeboStatus,
    GnssReading,
    ImuReading,
    NavFeedback,
    NavGoal,
    NavigationState,
    NavResult,
    PerceptionHealth,
    PerceptionState,
    Pose2D,
    RosStatus,
    RouteSummary,
    SafetyState,
    ScanSummary,
    SensorsState,
    StreamHealth,
    TelemetrySnapshot,
    TrackedObstacleSummary,
    UltrasonicReading,
    VehicleState,
)
from ..state_store import StateStore, StreamDef

GRAPH_MAX_AGE_S = 3.0
DOMAIN_GAP_NOTE = ("The YOLO checkpoint was trained on real campus photographs; Gazebo renders simple shapes. "
                   "Detections (or none) in simulation say nothing about real-world accuracy.")


def stream_defs(cfg: InterfaceConfig) -> list[StreamDef]:
    """Configured topics plus the derived TF pose stream."""
    defs = [StreamDef(name, s.topic, s.stale_after_s) for name, s in cfg.streams.items()]
    defs.append(StreamDef("tf_pose", f"/tf ({cfg.frames.map}→{cfg.frames.base})", cfg.tf.stale_after_s))
    return defs


class TelemetryBuilder:
    def __init__(self, cfg: InterfaceConfig, store: StateStore, gateway: Gateway,
                 scenario_status: Callable[[], ScenarioRunStatus], localization_max_std: float) -> None:
        self._cfg = cfg
        self._store = store
        self._gateway = gateway
        self._scenario_status = scenario_status
        self._loc_max = localization_max_std
        self._seq = 0

    # ------------------------------------------------------------ helpers
    def _fresh(self, name: str) -> Any:
        """Value of a stream only while it is fresh (event-driven streams: always, once received)."""
        h = self._store.health(name)
        return self._store.value(name) if h.status == "ok" else None

    def _stamp(self, name: str) -> float | None:
        rec = self._store.record(name)
        return None if rec is None else rec.source_stamp

    # ------------------------------------------------------------ sections
    def ros(self) -> RosStatus:
        if not self._gateway.available:
            return RosStatus(state="unavailable", detail=self._gateway.detail, node_name=None, peers_present=[],
                             peers_missing=list(self._cfg.peers.required_nodes), graph_node_count=0)
        graph = self._store.fresh_value("ros_graph", GRAPH_MAX_AGE_S)
        if graph is None:
            return RosStatus(state="starting", detail="waiting for the first ROS graph scan",
                             node_name="adas_dashboard_gateway", peers_present=[],
                             peers_missing=list(self._cfg.peers.required_nodes), graph_node_count=0)
        nodes = set(graph["nodes"])
        wanted = self._cfg.peers.required_nodes + self._cfg.peers.optional_nodes
        present = [n for n in wanted if n in nodes]
        missing = [n for n in self._cfg.peers.required_nodes if n not in nodes]
        if missing:
            detail = (f"connected to ROS 2, but simulator node(s) {', '.join(missing)} not found — is the "
                      f"simulation running?")
            state = "no_peers"
        else:
            detail, state = f"connected; {len(nodes)} simulator nodes in the graph", "connected"
        return RosStatus(state=state, detail=detail, node_name="adas_dashboard_gateway",
                         peers_present=present, peers_missing=missing, graph_node_count=len(nodes))

    def gazebo(self) -> GazeboStatus:
        clock = self._fresh("clock")
        if clock is not None:
            return GazeboStatus(connected=True, sim_time_s=clock, detail="/clock from Gazebo is advancing")
        h = self._store.health("clock")
        detail = "no /clock received (Gazebo not running?)" if h.status == "missing" else \
            f"/clock stale for {h.age_s:.1f} s (Gazebo stopped or paused)"
        return GazeboStatus(connected=False, sim_time_s=None, detail=detail)

    def vehicle(self) -> VehicleState:
        tf = self._fresh("tf_pose")
        odom = self._fresh("odometry")
        wheel = self._fresh("wheel_odometry")
        amcl = self._fresh("amcl_pose") if self._node_alive("amcl") else None
        std = amcl["std_xy"] if amcl else None
        return VehicleState(
            pose_map=Pose2D(**tf, stamp=self._stamp("tf_pose")) if tf else None,
            pose_odom=Pose2D(x=odom["x"], y=odom["y"], yaw=odom["yaw"], frame=odom["frame"],
                             stamp=self._stamp("odometry")) if odom and odom["x"] is not None else None,
            speed_mps=odom["v"] if odom else None, yaw_rate_rps=odom["omega"] if odom else None,
            wheel_speed_mps=wheel["v"] if wheel else None,
            steering_angle_rad=self._fresh("steering_angle"), steering_command_rad=self._fresh("steering_command"),
            throttle=self._fresh("throttle_position"), brake=self._fresh("brake_position"),
            speed_command_mps=self._fresh("speed_command"),
            localization_std_m=std, localization_yaw_std_rad=amcl["std_yaw"] if amcl else None,
            localization_ok=None if std is None else std <= self._loc_max, localization_threshold_m=self._loc_max)

    def safety(self) -> SafetyState:
        state = self._store.value("safety_state") if self._ros_connected() else None
        status = self._fresh("safety_status") or {}
        if "_parse_error" in status:
            status = {}
        endpoints = self._store.fresh_value("ros_endpoints", GRAPH_MAX_AGE_S) or {}
        return SafetyState(
            state=state, stop_active=self._fresh("safety_stop_active"),
            reasons=[str(r) for r in status.get("reasons", [])], hold_reason=str(status.get("hold_reason", "")),
            obstacle_distance_m=status.get("obstacle_distance_m"),
            localization_std_m=status.get("localization_std_m"),
            commanded_speed_mps=status.get("commanded_speed"), measured_speed_mps=status.get("measured_speed"),
            sensor_age_s=status.get("sensor_age_s", {}), ultrasonic_m=status.get("ultrasonic_m", {}),
            event_count=status.get("events"), status_stamp=status.get("stamp"),
            services_ready={k: bool(v) for k, v in endpoints.get("services", {}).items()})

    def _node_alive(self, name: str) -> bool:
        graph = self._store.fresh_value("ros_graph", GRAPH_MAX_AGE_S)
        return bool(graph) and name in graph["nodes"]

    def _ros_connected(self) -> bool:
        return self.ros().state == "connected"

    def navigation(self) -> NavigationState:
        endpoints = self._store.fresh_value("ros_endpoints", GRAPH_MAX_AGE_S) or {}
        server = bool(endpoints.get("navigate_to_pose", False))
        diags = self._fresh("diagnostics") or {}
        nav_diag = next((d for n, d in diags.items() if n.startswith("lifecycle_manager_navigation")), None)
        active = None if nav_diag is None else nav_diag["level"] == "OK"
        detail = nav_diag["message"] if nav_diag else "no Nav2 lifecycle diagnostics received"
        status_msg = self._store.value("nav_status") if server else None
        latest = status_msg["latest"] if status_msg else None
        if not server:
            status = "unavailable"
        elif latest is None:
            status = "idle"
        else:
            status = latest["status"]
        fb = self._store.value("nav_feedback") if latest and latest["status"] not in TERMINAL_GOAL_STATUSES else None
        if fb and latest and fb["goal_id"] != latest["goal_id"]:
            fb = None
        plan = self._store.value("plan") if server else None
        goal = self._store.value("dashboard_goal")
        result = self._store.value("nav_result")
        return NavigationState(
            action_server_ready=server, nav2_active=active, nav2_detail=detail, status=status,
            active_goal_id=latest["goal_id"] if latest and latest["status"] not in TERMINAL_GOAL_STATUSES else None,
            dashboard_goal=NavGoal(**goal) if goal else None,
            feedback=NavFeedback(**{**fb, "current_pose": Pose2D(**fb["current_pose"]) if fb["current_pose"]["x"]
                                    is not None else None}) if fb else None,
            plan_points=len(plan["points"]) if plan else 0, plan_length_m=plan["length_m"] if plan else None,
            last_result=NavResult(**result) if result else None)

    def perception(self) -> PerceptionState:
        st = self._fresh("perception_status") or {}
        det = self._fresh("detections")
        model = st.get("model_path")
        return PerceptionState(
            available=st.get("available") if st and "_parse_error" not in st else None,
            reason=str(st.get("reason", "")) if st else "no /perception/status received",
            model_name=PurePath(model).name if isinstance(model, str) and model else None,
            task=st.get("task"), num_classes=st.get("num_classes"), class_names=list(st.get("class_names", [])),
            frames_processed=st.get("frames_processed"), last_inference_ms=st.get("last_inference_ms"),
            detections=det["detections"] if det else [], detections_stamp=self._stamp("detections") if det else None,
            detection_frame=det["frame"] if det else None, note=DOMAIN_GAP_NOTE)

    def sensors(self) -> SensorsState:
        imu = self._fresh("imu")
        gnss = self._fresh("gnss")
        scan = self._fresh("scan")
        diags = self._fresh("diagnostics") or {}
        us = []
        for name in self._cfg.ultrasonic_streams():
            r = self._fresh(name)
            us.append(UltrasonicReading(name=name, range_m=r["range_m"] if r else None,
                                        no_echo=bool(r["no_echo"]) if r else False,
                                        min_range_m=r["min_range_m"] if r else None,
                                        max_range_m=r["max_range_m"] if r else None,
                                        stamp=self._stamp(name) if r else None))
        return SensorsState(
            imu=ImuReading(**imu, stamp=self._stamp("imu")) if imu else None,
            gnss=GnssReading(**gnss, placeholder_datum=True, stamp=self._stamp("gnss")) if gnss else None,
            ultrasonic=us,
            scan=ScanSummary(frame=scan["frame"], n_beams=scan["n_beams"], n_valid=scan["n_valid"],
                             min_range_m=scan["min_range"], angle_min=scan["angle_min"],
                             angle_max=scan["angle_max"], range_max=scan["range_max"],
                             stamp=self._stamp("scan")) if scan else None,
            diagnostics=[DiagnosticEntry(**d) for d in diags.values()],
            camera_available=self._store.is_fresh("camera"),
            camera_annotated_available=self._store.is_fresh("camera_annotated"))

    def behavior(self) -> BehaviorTelemetry:
        """Behaviour layer: shown only while /behavior/state is fresh; nothing is inferred client-side."""
        b = self._fresh("behavior_state")
        plan = self._fresh("local_plan") or {}
        tracks = self._fresh("tracked_obstacles")
        route = self._fresh("route_state")
        if b is None:
            h = self._store.health("behavior_state")
            detail = ("no /behavior/state received (behaviour planner not running?)" if h.status == "missing"
                      else f"/behavior/state stale for {h.age_s:.1f} s")
        else:
            detail = "live from adas_behavior_planner"
        primary = b.get("primary_obstacle_id") if b else None
        obstacles = [TrackedObstacleSummary(**{k: v for k, v in o.items() if k not in ("radius", "predicted")},
                                            primary=o["id"] == primary)
                     for o in (tracks or {}).get("obstacles", [])]
        r = None
        if route:
            r = RouteSummary(**{k: v for k, v in route.items() if k != "original_route"})
        health = PerceptionHealth(**tracks["health"]) if tracks else None
        return BehaviorTelemetry(
            available=b is not None, detail=detail,
            state=b["state"] if b else None, previous_state=b["previous_state"] if b else None,
            time_in_state_s=b["time_in_state_s"] if b else None, decision=b["decision"] if b else None,
            bypass_side=b["bypass_side"] if b else None, speed_cap_mps=b["speed_cap_mps"] if b else None,
            primary_obstacle_id=primary, primary_obstacle_class=b["primary_obstacle_class"] if b else None,
            primary_obstacle_distance_m=b["primary_obstacle_distance_m"] if b else None,
            obstacle_in_route=b["obstacle_in_route"] if b else None, explanation=b["explanation"] if b else "",
            reasons=b["reasons"] if b else [], left_bypass_status=b["left_bypass_status"] if b else "",
            right_bypass_status=b["right_bypass_status"] if b else "",
            checklist=[ChecklistEntry(**c) for c in b["checklist"]] if b else [],
            rejoin_status=b["rejoin_status"] if b else None, supervisor_state=b["supervisor_state"] if b else None,
            distance_to_goal_m=b["distance_to_goal_m"] if b else None, counters=b["counters"] if b else {},
            selected_candidate=plan.get("selected"), nav2_plan_validated=plan.get("nav2_plan_validated"),
            nav2_plan_violations=plan.get("nav2_plan_violations", []), route=r, obstacles=obstacles,
            perception_health=health)

    def streams(self) -> list[StreamHealth]:
        return self._store.all_health()

    def snapshot(self) -> TelemetrySnapshot:
        self._seq += 1
        return TelemetrySnapshot(seq=self._seq, server_time=time.time(), notice=SIMULATION_NOTICE, ros=self.ros(),
                                 gazebo=self.gazebo(), vehicle=self.vehicle(), safety=self.safety(),
                                 navigation=self.navigation(), perception=self.perception(), sensors=self.sensors(),
                                 behavior=self.behavior(), streams=self.streams(), scenario=self._scenario_status())
