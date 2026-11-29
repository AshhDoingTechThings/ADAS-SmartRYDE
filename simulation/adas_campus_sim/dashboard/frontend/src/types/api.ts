/**
 * Typed contract with the FastAPI backend (dashboard/backend/adas_dashboard/schemas).
 * Field names must match the Pydantic models; backend tests/test_contract.py checks this.
 * `null` always means "not received / not available" — the UI shows it as such.
 */

export type StreamStatus = "ok" | "stale" | "missing";
export type EventLevel = "info" | "warn" | "error";
export type EventSource = "safety" | "navigation" | "scenario" | "ros" | "stream" | "backend" | "perception";

export interface StreamHealth {
  name: string;
  topic: string;
  status: StreamStatus;
  age_s: number | null;
  source_stamp: number | null;
  rate_hz: number | null;
  stale_after_s: number;
  message_count: number;
}

export interface Pose2D {
  x: number;
  y: number;
  yaw: number;
  frame: string;
  stamp: number | null;
}

export interface RosStatus {
  state: "unavailable" | "starting" | "no_peers" | "connected";
  detail: string;
  node_name: string | null;
  peers_present: string[];
  peers_missing: string[];
  graph_node_count: number;
}

export interface GazeboStatus {
  connected: boolean;
  sim_time_s: number | null;
  detail: string;
}

export interface VehicleState {
  pose_map: Pose2D | null;
  pose_odom: Pose2D | null;
  speed_mps: number | null;
  yaw_rate_rps: number | null;
  wheel_speed_mps: number | null;
  steering_angle_rad: number | null;
  steering_command_rad: number | null;
  throttle: number | null;
  brake: number | null;
  speed_command_mps: number | null;
  localization_std_m: number | null;
  localization_yaw_std_rad: number | null;
  localization_ok: boolean | null;
  localization_threshold_m: number;
}

export interface SafetyState {
  state: string | null;
  stop_active: boolean | null;
  reasons: string[];
  hold_reason: string;
  obstacle_distance_m: number | null;
  localization_std_m: number | null;
  commanded_speed_mps: number | null;
  measured_speed_mps: number | null;
  sensor_age_s: Record<string, number | null>;
  ultrasonic_m: Record<string, number | null>;
  event_count: number | null;
  status_stamp: number | null;
  services_ready: Record<string, boolean>;
}

export type NavStatus =
  | "unavailable" | "idle" | "accepted" | "executing" | "canceling" | "succeeded" | "canceled" | "aborted" | "unknown";

export interface NavGoal {
  goal_id: string | null;
  x: number;
  y: number;
  yaw: number;
  waypoint: string | null;
  sent_wall_time: number;
}

export interface NavFeedback {
  goal_id: string | null;
  distance_remaining_m: number;
  eta_s: number;
  navigation_time_s: number;
  recoveries: number;
  current_pose: Pose2D | null;
}

export interface NavResult {
  goal_id: string | null;
  status: NavStatus;
  wall_time: number;
}

export interface NavigationState {
  action_server_ready: boolean;
  nav2_active: boolean | null;
  nav2_detail: string;
  status: NavStatus;
  active_goal_id: string | null;
  dashboard_goal: NavGoal | null;
  feedback: NavFeedback | null;
  plan_points: number;
  plan_length_m: number | null;
  last_result: NavResult | null;
}

export interface Detection {
  class_name: string;
  score: number;
  cx: number;
  cy: number;
  width: number;
  height: number;
}

export interface PerceptionState {
  available: boolean | null;
  reason: string;
  model_name: string | null;
  task: string | null;
  num_classes: number | null;
  class_names: string[];
  frames_processed: number | null;
  last_inference_ms: number | null;
  detections: Detection[];
  detections_stamp: number | null;
  detection_frame: string | null;
  note: string;
}

export interface UltrasonicReading {
  name: string;
  range_m: number | null;
  no_echo: boolean;
  min_range_m: number | null;
  max_range_m: number | null;
  stamp: number | null;
}

export interface ImuReading {
  roll: number;
  pitch: number;
  yaw: number;
  angular_velocity_z: number;
  linear_acceleration: [number, number, number];
  frame: string;
  stamp: number | null;
}

export interface GnssReading {
  latitude: number;
  longitude: number;
  altitude: number;
  status: number;
  status_text: string;
  horizontal_std_m: number | null;
  placeholder_datum: boolean;
  frame: string;
  stamp: number | null;
}

export interface ScanSummary {
  frame: string;
  n_beams: number;
  n_valid: number;
  min_range_m: number | null;
  angle_min: number;
  angle_max: number;
  range_max: number;
  stamp: number | null;
}

export interface DiagnosticEntry {
  name: string;
  level: "OK" | "WARN" | "ERROR" | "STALE";
  message: string;
  hardware_id: string;
}

export interface SensorsState {
  imu: ImuReading | null;
  gnss: GnssReading | null;
  ultrasonic: UltrasonicReading[];
  scan: ScanSummary | null;
  diagnostics: DiagnosticEntry[];
  camera_available: boolean;
  camera_annotated_available: boolean;
}

export interface TimelineEvent {
  seq: number;
  wall_time: number;
  level: EventLevel;
  source: EventSource;
  message: string;
}

export type RunState = "idle" | "starting" | "running" | "stopping" | "finished" | "failed" | "stopped";

export interface ScenarioRunStatus {
  state: RunState;
  run_id: string | null;
  scenario: string | null;
  started_wall_time: number | null;
  ended_wall_time: number | null;
  exit_code: number | null;
  pid: number | null;
  passed: boolean | null;
  report_id: string | null;
  message: string;
  enabled: boolean;
  disabled_reason: string;
}

// ------------------------------------------------------------------ behaviour layer (adas_behavior_planner)
export interface ChecklistEntry {
  number: number;
  name: string;
  passed: boolean;
  detail: string;
}

export interface TrackedObstacleSummary {
  id: number;
  semantic_class: string;
  class_source: string;
  class_confidence: number | null;
  person_possible: boolean;
  camera_confirmed: boolean;
  sensor_conflict: boolean;
  conflict_reason: string;
  x: number;
  y: number;
  distance_m: number | null;
  speed_mps: number | null;
  motion: string;
  tracking_confidence: number | null;
  primary: boolean;
}

export interface RouteSummary {
  has_route: boolean;
  destination_id: number;
  route_version: number;
  replan_count: number;
  progress: number | null;
  distance_remaining_m: number | null;
  deviation_from_original_m: number | null;
  destination_preserved: boolean;
  navigation_status: string;
  geometry_status: string;
  route_length_m: number | null;
}

export interface PerceptionHealth {
  lidar_ok: boolean;
  camera_ok: boolean;
  localization_ok: boolean;
  calibration_valid: boolean;
  calibration_status: string;
  camera_sources: string[];
}

export interface BehaviorTelemetry {
  available: boolean;
  detail: string;
  state: string | null;
  previous_state: string | null;
  time_in_state_s: number | null;
  decision: string | null;
  bypass_side: string | null;
  speed_cap_mps: number | null;
  primary_obstacle_id: number | null;
  primary_obstacle_class: string | null;
  primary_obstacle_distance_m: number | null;
  obstacle_in_route: boolean | null;
  explanation: string;
  reasons: string[];
  left_bypass_status: string;
  right_bypass_status: string;
  checklist: ChecklistEntry[];
  rejoin_status: string | null;
  supervisor_state: string | null;
  distance_to_goal_m: number | null;
  counters: Record<string, number>;
  selected_candidate: string | null;
  nav2_plan_validated: boolean | null;
  nav2_plan_violations: string[];
  route: RouteSummary | null;
  obstacles: TrackedObstacleSummary[];
  perception_health: PerceptionHealth | null;
}

export interface TelemetrySnapshot {
  type: "telemetry";
  seq: number;
  server_time: number;
  mode: "live";
  simulation_only: true;
  notice: string;
  ros: RosStatus;
  gazebo: GazeboStatus;
  vehicle: VehicleState;
  safety: SafetyState;
  navigation: NavigationState;
  perception: PerceptionState;
  sensors: SensorsState;
  behavior: BehaviorTelemetry;
  streams: StreamHealth[];
  scenario: ScenarioRunStatus;
}

// ------------------------------------------------------------------ WebSocket-only messages
export interface ScanMessage {
  type: "scan";
  seq: number;
  stamp: number | null;
  frame: string;
  points: [number, number][];
  laser_pose: Pose2D | null;
  range_max: number;
}

export interface CameraMessage {
  type: "camera";
  stream: "camera" | "camera_annotated";
  topic: string;
  seq: number;
  stamp: number | null;
  width: number;
  height: number;
  jpeg_base64: string;
}

export interface PlanMessage {
  type: "plan";
  seq: number;
  stamp: number | null;
  frame: string;
  points: [number, number][];
  length_m: number;
}

export interface EventMessage {
  type: "event";
  event: TimelineEvent;
}

export interface HelloMessage {
  type: "hello";
  server_version: string;
  interface_version: number;
  simulation_only: true;
  notice: string;
}

export interface PongMessage {
  type: "pong";
  nonce: string | null;
  server_time: number;
}

export interface ErrorMessage {
  type: "error";
  message: string;
}

export interface CandidatePath {
  name: string;
  valid: boolean;
  selected: boolean;
  points: [number, number][];
  reasons: string[];
  cost: number | null;
  min_person_clearance_m: number | null;
}

export interface TrackGeometry {
  id: number;
  semantic_class: string;
  x: number;
  y: number;
  radius: number;
  predicted: [number, number, number] | null;
  person_possible: boolean;
  primary: boolean;
}

export interface BehaviorGeometryMessage {
  type: "behavior_geometry";
  seq: number;
  frame: string;
  original_route: [number, number][];
  candidates: CandidatePath[];
  tracks: TrackGeometry[];
}

export type ServerMessage =
  | TelemetrySnapshot | ScanMessage | CameraMessage | PlanMessage | BehaviorGeometryMessage | EventMessage
  | HelloMessage | PongMessage | ErrorMessage;

// ------------------------------------------------------------------ REST
export interface HealthResponse {
  status: "ok";
  version: string;
  server_time: number;
  uptime_s: number;
  simulation_only: true;
  hardware_outputs_enabled: false;
  ros: RosStatus;
  gazebo: GazeboStatus;
  websocket_clients: number;
  frontend_served: boolean;
}

export interface InterfaceEntry {
  key: string;
  name: string;
  type_name: string;
  kind: string;
  direction: "subscribe" | "service_call" | "action_client";
  stale_after_s: number | null;
}

export interface Capabilities {
  version: string;
  simulation_only: true;
  hardware_outputs_enabled: false;
  notice: string;
  ros_available: boolean;
  ros_detail: string;
  scenario_runner_available: boolean;
  scenario_runner_detail: string;
  replay_reports: number;
  frontend_served: boolean;
  interfaces: InterfaceEntry[];
  frames: Record<string, string>;
  telemetry_rates_hz: Record<string, number>;
}

export interface MapRaster {
  name: string;
  url: string;
  resolution: number;
  origin_x: number;
  origin_y: number;
  width_px: number;
  height_px: number;
  width_m: number;
  height_m: number;
  description: string;
}

export interface Waypoint {
  name: string;
  x: number;
  y: number;
  yaw: number;
  drivable: boolean;
}

export interface Route {
  name: string;
  start: string;
  goal: string;
}

export interface VehicleGeometry {
  provisional: boolean;
  wheelbase: number;
  body_length: number;
  body_width: number;
  rear_overhang: number;
  track_front: number;
  track_rear: number;
  wheel_radius: number;
  roof_height: number;
  max_speed: number;
  max_steering_angle_deg: number;
}

export interface SensorMount {
  name: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
}

export interface SensorGeometry {
  lidar: SensorMount;
  lidar_range_max: number;
  lidar_angle_min: number;
  lidar_angle_max: number;
  camera: SensorMount;
  camera_hfov_rad: number;
  ultrasonic: SensorMount[];
  ultrasonic_range_max: number;
  ultrasonic_fov_rad: number;
}

export interface Bounds {
  min_x: number;
  min_y: number;
  max_x: number;
  max_y: number;
}

export type Position = [number, number];

export interface GeoFeature {
  type: "Feature";
  properties: { kind: string; name?: string; width?: number; height?: number; radius?: number;
    canopy_radius?: number; length?: number; yaw?: number; [key: string]: unknown };
  geometry:
    | { type: "Point"; coordinates: Position }
    | { type: "LineString"; coordinates: Position[] }
    | { type: "Polygon"; coordinates: Position[][] };
}

export interface CampusGeoJson {
  type: "FeatureCollection";
  properties: Record<string, unknown>;
  features: GeoFeature[];
}

export interface MapMetadata {
  frame: string;
  title: string;
  provisional: boolean;
  warning: string;
  bounds: Bounds;
  occupancy: MapRaster;
  keepout: MapRaster;
  waypoints: Waypoint[];
  routes: Route[];
  vehicle: VehicleGeometry;
  sensors: SensorGeometry;
  localization_max_std_m: number;
  geojson: CampusGeoJson;
}

export type SafetyCommand = "arm" | "disarm" | "estop" | "reset_estop";

export interface SafetyCommandResult {
  command: SafetyCommand;
  service: string;
  called: boolean;
  success: boolean;
  message: string;
  wall_time: number;
}

export interface NavGoalRequest {
  waypoint?: string;
  x?: number;
  y?: number;
  yaw?: number;
  confirm?: boolean;
}

export interface GoalValidation {
  valid: boolean;
  reason: string;
  x: number | null;
  y: number | null;
  yaw: number | null;
  waypoint: string | null;
  frame: string;
}

export interface NavGoalResult {
  accepted: boolean;
  goal_id: string | null;
  message: string;
  validation: GoalValidation;
}

export interface NavCancelResult {
  success: boolean;
  message: string;
}

export interface ScenarioInfo {
  name: string;
  number: string;
  purpose: string;
  expected: string;
  start: string | null;
  goal: string | null;
  fault: string | null;
  has_pedestrian: boolean;
  obstacle_count: number;
}

export interface ScenarioCatalog {
  scenarios: ScenarioInfo[];
  run: ScenarioRunStatus;
  result_sources: string[];
}

export interface ReportSummary {
  source: string;
  report_id: string;
  scenario: string;
  number: string | null;
  passed: boolean | null;
  checks_passed: number;
  checks_total: number;
  sim_duration_s: number | null;
  wall_duration_s: number | null;
  file_time: string;
}

export interface ReportCheck {
  name: string;
  passed: boolean;
  value: unknown;
  threshold: unknown;
  note: string;
}

export interface ReportObstacle {
  kind?: string;
  name?: string;
  poly?: Position[];
  [key: string]: unknown;
}

export interface ScenarioReport {
  summary: ReportSummary;
  scenario: string;
  purpose: string;
  expected: string;
  map: string;
  passed: boolean | null;
  start: { x: number; y: number; yaw: number } | null;
  goal: { x: number; y: number; yaw: number } | null;
  checks: ReportCheck[];
  metrics: Record<string, unknown>;
  ground_truth_trajectory: number[][];
  obstacles: ReportObstacle[];
  last_plan: number[][];
  state_transitions: [number, string][];
  log: string[];
}

export interface RunLog {
  run_id: string | null;
  lines: string[];
  truncated: boolean;
}

export interface EventsResponse {
  events: TimelineEvent[];
}
