/** Test fixtures shaped exactly like the backend contract (src/types/api.ts). */
import { vi } from "vitest";
import type { BehaviorTelemetry, MapMetadata, ScenarioReport, StreamHealth, TelemetrySnapshot } from "../types/api";

/** Behaviour section as the backend reports it when /behavior/state is not received. */
export function behaviorUnavailable(): BehaviorTelemetry {
  return {
    available: false, detail: "no /behavior/state received (behaviour planner not running?)", state: null, previous_state: null,
    time_in_state_s: null, decision: null, bypass_side: null, speed_cap_mps: null, primary_obstacle_id: null, primary_obstacle_class: null,
    primary_obstacle_distance_m: null, obstacle_in_route: null, explanation: "", reasons: [], left_bypass_status: "", right_bypass_status: "",
    checklist: [], rejoin_status: null, supervisor_state: null, distance_to_goal_m: null, counters: {}, selected_candidate: null,
    nav2_plan_validated: null, nav2_plan_violations: [], route: null, obstacles: [], perception_health: null,
  };
}

/** A waiting decision exactly as adas_behavior_planner publishes it. */
export function behaviorWaiting(): BehaviorTelemetry {
  return {
    ...behaviorUnavailable(), available: true, detail: "live from adas_behavior_planner", state: "WAIT_FOR_CLEAR_PATH",
    previous_state: "ASSESS_BYPASS", time_in_state_s: 4.2, decision: "STOP_AND_WAIT", bypass_side: "NONE", speed_cap_mps: 0,
    primary_obstacle_id: 7, primary_obstacle_class: "PERSON", primary_obstacle_distance_m: 3.1, obstacle_in_route: true,
    explanation: "Pedestrian detected in route -> Cart stopped at the stand-off point -> Right bypass rejected: insufficient clearance -> Waiting for the path to clear",
    reasons: ["CHECK_3_FAILED(Full footprint passes with the pedestrian buffer: min person clearance 0.62 m (>= 1.0))"],
    left_bypass_status: "REJECTED: ENTERS_FOOTPATH_OR_KERB_BUFFER", right_bypass_status: "REJECTED: PERSON_CLEARANCE(#7 0.62 m < 1.00 m)",
    checklist: [
      { number: 1, name: "Sufficient verified road width", passed: true, detail: "free road left 3.2 m / right 1.1 m, needed 2.4 m" },
      { number: 3, name: "Full footprint passes with the pedestrian buffer", passed: false, detail: "min person clearance 0.62 m (>= 1.0)" },
    ],
    rejoin_status: "NOT_APPLICABLE", supervisor_state: "AUTONOMOUS_SIM", distance_to_goal_m: 21.4,
    counters: { bypasses_started: 0, bypasses_completed: 0, bypasses_aborted: 0, bypasses_rejected: 1 },
    selected_candidate: null, nav2_plan_validated: true,
    route: { has_route: true, destination_id: 1, route_version: 3, replan_count: 2, progress: 0.42, distance_remaining_m: 21.4,
      deviation_from_original_m: 0.08, destination_preserved: true, navigation_status: "ACTIVE", geometry_status: "SIMULATION_GROUND_TRUTH", route_length_m: 38 },
    obstacles: [{ id: 7, semantic_class: "PERSON", class_source: "FUSED", class_confidence: 0.93, person_possible: true, camera_confirmed: true,
      sensor_conflict: false, conflict_reason: "", x: 66, y: -1.6, distance_m: 3.1, speed_mps: 0.02, motion: "STATIONARY", tracking_confidence: 0.9, primary: true }],
    perception_health: { lidar_ok: true, camera_ok: true, localization_ok: true, calibration_valid: true,
      calibration_status: "SIMULATION ONLY: accepted", camera_sources: ["CAMERA_SIM_SEMANTIC", "CAMERA_YOLO"] },
  };
}

export function stream(name: string, topic: string, status: StreamHealth["status"] = "ok", staleAfter = 1): StreamHealth {
  return {
    name, topic, status, stale_after_s: staleAfter, message_count: status === "missing" ? 0 : 42,
    age_s: status === "missing" ? null : status === "stale" ? 7.5 : 0.05, source_stamp: status === "missing" ? null : 120.5,
    rate_hz: status === "ok" ? 10 : null,
  };
}

export function makeSnapshot(overrides: Partial<TelemetrySnapshot> = {}): TelemetrySnapshot {
  return {
    type: "telemetry",
    seq: 1,
    server_time: Date.now() / 1000,
    mode: "live",
    simulation_only: true,
    notice: "SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED",
    ros: { state: "connected", detail: "connected; 25 simulator nodes in the graph", node_name: "adas_dashboard_gateway", peers_present: ["safety_supervisor", "gz_bridge"], peers_missing: [], graph_node_count: 25 },
    gazebo: { connected: true, sim_time_s: 120.5, detail: "/clock from Gazebo is advancing" },
    vehicle: {
      pose_map: { x: 18, y: 0, yaw: 0, frame: "map", stamp: 120.4 }, pose_odom: { x: 0, y: 0, yaw: 0, frame: "odom", stamp: 120.4 },
      speed_mps: 0.42, yaw_rate_rps: 0, wheel_speed_mps: 0.41, steering_angle_rad: 0.05, steering_command_rad: 0.05, throttle: 0.3,
      brake: 0, speed_command_mps: 0.45, localization_std_m: 0.12, localization_yaw_std_rad: 0.03, localization_ok: true, localization_threshold_m: 0.8,
    },
    safety: {
      state: "AUTONOMOUS_SIM", stop_active: false, reasons: [], hold_reason: "", obstacle_distance_m: null, localization_std_m: 0.12,
      commanded_speed_mps: 0.45, measured_speed_mps: 0.42, sensor_age_s: { scan: 0.1, odometry: 0.02, camera: 0.08 }, ultrasonic_m: {},
      event_count: 2, status_stamp: 120, services_ready: { arm: true, disarm: true, estop: true, reset_estop: true },
    },
    navigation: {
      action_server_ready: true, nav2_active: true, nav2_detail: "Managed nodes are active", status: "idle", active_goal_id: null,
      dashboard_goal: null, feedback: null, plan_points: 0, plan_length_m: null, last_result: null,
    },
    perception: {
      available: true, reason: "", model_name: "campus_yolov8n_train4_best.pt", task: "detect", num_classes: 21, class_names: ["A-BLOCK"],
      frames_processed: 99, last_inference_ms: 81.2, detections: [], detections_stamp: 120.2, detection_frame: "camera_optical_frame",
      note: "domain gap note",
    },
    sensors: {
      imu: null, gnss: null, scan: null, diagnostics: [],
      ultrasonic: [{ name: "ultrasonic_front_center", range_m: null, no_echo: true, min_range_m: 0.03, max_range_m: 4.5, stamp: 120 }],
      camera_available: true, camera_annotated_available: false,
    },
    behavior: behaviorUnavailable(),
    streams: [stream("camera", "/camera/image_raw"), stream("scan", "/scan"), stream("plan", "/plan", "missing", 0)],
    scenario: { state: "idle", run_id: null, scenario: null, started_wall_time: null, ended_wall_time: null, exit_code: null, pid: null, passed: null, report_id: null, message: "", enabled: true, disabled_reason: "" },
    ...overrides,
  };
}

export const sampleMap: MapMetadata = {
  frame: "map",
  title: "PROVISIONAL — NOT AN ACCURATE VJIT MAP",
  provisional: true,
  warning: "PROVISIONAL MAP — NOT A SURVEYED VJIT CAMPUS MAP",
  bounds: { min_x: -19.2, min_y: -45.2, max_x: 129.2, max_y: 109.2 },
  occupancy: { name: "occupancy", url: "/api/map/layers/occupancy.png", resolution: 0.1, origin_x: -19.2, origin_y: -45.2, width_px: 1484, height_px: 1544, width_m: 148.4, height_m: 154.4, description: "" },
  keepout: { name: "keepout", url: "/api/map/layers/keepout.png", resolution: 0.2, origin_x: -19.2, origin_y: -45.2, width_px: 742, height_px: 772, width_m: 148.4, height_m: 154.4, description: "" },
  waypoints: [
    { name: "A_BLOCK_GATE", x: 18, y: 0, yaw: 0, drivable: true },
    { name: "C_BLOCK_DROPOFF", x: 70, y: 69, yaw: 1.5708, drivable: true },
  ],
  routes: [{ name: "a_block_to_c_block", start: "A_BLOCK_GATE", goal: "C_BLOCK_DROPOFF" }],
  vehicle: { provisional: true, wheelbase: 1.65, body_length: 2.4, body_width: 1.2, rear_overhang: 0.35, track_front: 0.9, track_rear: 0.98, wheel_radius: 0.23, roof_height: 1.85, max_speed: 0.5, max_steering_angle_deg: 30 },
  sensors: {
    lidar: { name: "lidar", x: 2.1, y: 0, z: 0.37, yaw: 0 }, lidar_range_max: 12, lidar_angle_min: -2.0944, lidar_angle_max: 2.0944,
    camera: { name: "camera", x: 1.45, y: 0, z: 1.37, yaw: 0 }, camera_hfov_rad: 1.2, ultrasonic: [], ultrasonic_range_max: 4.5, ultrasonic_fov_rad: 0.52,
  },
  localization_max_std_m: 0.8,
  geojson: {
    type: "FeatureCollection",
    properties: { verified: false },
    features: [
      { type: "Feature", properties: { kind: "road", name: "MAIN-ROAD [PLACEHOLDER]", width: 6 }, geometry: { type: "LineString", coordinates: [[-5, 0], [100, 0]] } },
      { type: "Feature", properties: { kind: "building", name: "A-BLOCK [PLACEHOLDER]", height: 12 }, geometry: { type: "Polygon", coordinates: [[[5, -30], [32, -30], [32, -9], [5, -9], [5, -30]]] } },
    ],
  },
};

export const sampleReport: ScenarioReport = {
  summary: { source: "latest", report_id: "estop_reset", scenario: "estop_reset", number: "9", passed: true, checks_passed: 2, checks_total: 2, sim_duration_s: 87.3, wall_duration_s: 90, file_time: "2026-11-28T00:00:00+00:00" },
  scenario: "estop_reset",
  purpose: "Operator E-stop while driving, then reset.",
  expected: "EMERGENCY_STOP latches immediately",
  map: "PROVISIONAL - NOT AN ACCURATE VJIT MAP",
  passed: true,
  start: { x: 2, y: 0, yaw: 0 },
  goal: { x: 40, y: 0, yaw: 0 },
  checks: [
    { name: "estop_latched", passed: true, value: "EMERGENCY_STOP", threshold: null, note: "" },
    { name: "goal_reached", passed: true, value: 0.448, threshold: 1.0, note: "" },
  ],
  metrics: { sim_duration_s: 87.3, final_distance_to_goal_m: 0.448 },
  ground_truth_trajectory: [[10, 2, 0, 0], [20, 7, 0, 0], [30, 12, 0, 0]],
  obstacles: [],
  last_plan: [[2, 0], [40, 0]],
  state_transitions: [[10, "DISARMED"], [12, "AUTONOMOUS_SIM"], [25, "EMERGENCY_STOP"]],
  log: ["[SCENARIO estop_reset] t=  11.00s armed", "[SCENARIO estop_reset] t=  25.00s service /safety/estop: OK"],
};

/** Minimal controllable WebSocket stand-in. */
export class FakeSocket {
  static instances: FakeSocket[] = [];
  readyState = 0;
  sent: string[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((ev: { data: string }) => void) | null = null;
  onclose: (() => void) | null = null;
  onerror: (() => void) | null = null;
  constructor(public url: string) {
    FakeSocket.instances.push(this);
  }
  send(data: string) {
    this.sent.push(data);
  }
  close() {
    this.readyState = 3;
    this.onclose?.();
  }
  open() {
    this.readyState = 1;
    this.onopen?.();
  }
  emit(msg: unknown) {
    this.onmessage?.({ data: JSON.stringify(msg) });
  }
  static latest(): FakeSocket {
    const s = FakeSocket.instances[FakeSocket.instances.length - 1];
    if (!s) throw new Error("no socket created");
    return s;
  }
}

export const socketFactory = (url: string) => new FakeSocket(url) as unknown as WebSocket;

type Handler = (url: string, init?: RequestInit) => { status?: number; body: unknown } | undefined;

/** Stub global fetch with per-URL JSON responses; unknown URLs fail like an unreachable backend. */
export function stubFetch(handler: Handler) {
  const fn = vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = typeof input === "string" ? input : input.toString();
    const r = handler(url, init);
    if (!r) throw new TypeError("network error");
    return new Response(JSON.stringify(r.body), { status: r.status ?? 200, headers: { "Content-Type": "application/json" } });
  });
  vi.stubGlobal("fetch", fn);
  return fn;
}
