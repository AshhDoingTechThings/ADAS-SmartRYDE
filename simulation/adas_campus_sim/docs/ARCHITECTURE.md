# Architecture

Simulation MVP for **ADAS Campus Cruise**: a low-speed, 2-seat electric golf cart converted for autonomous campus navigation. Everything here is **simulation only**. No package imports or drives GPIO, PWM, serial or CAN, and a workspace test (`tests/test_workspace_safety.py`) enforces this.

## 1. Data flow

```text
                         Gazebo Harmonic (gz sim -s, world: PROVISIONAL campus)
   ┌──────────────────────────────────────────────────────────────────────────────────────┐
   │ golf cart (URDF→SDF): Ackermann knuckles + rear drive joints                          │
   │ sensors: gpu_lidar 2D (RPLIDAR A1M8 model) · camera (IMX477 model) · IMU · NavSat ·   │
   │          4× narrow gpu_lidar (A02YYUW ultrasonic stand-ins) · joint states            │
   │ evaluation only: PosePublisher ground truth                                           │
   └───────────────┬───────────────────────────────────────────────▲──────────────────────┘
                   │ ros_gz_bridge (generated config)               │ std_msgs/Float64 joint commands
                   ▼                                                │
 /sim/scan_raw  /sim/camera/image_raw  /imu/data  /gps/fix  /joint_states  /sim/ultrasonic/*
      │                │                                │              │
      ▼                ▼                                ▼              ▼
 sensor_fault_injector (test tool; relays + can drop)   wheel_odometry  ultrasonic_range_converter
      │ /scan          │ /camera/image_raw             │ /wheel/odometry_raw → (relay) → /wheel/odometry
      │                │                                │              │ /ultrasonic/* (Range)
      │                ├──► yolo_detector ──► /perception/detections, /perception/image_annotated
      │                │                                ▼
      │                │                     robot_localization EKF (wheel odom + IMU yaw rate)
      │                │                                │ TF odom→base_footprint, /odometry/filtered
      ▼                │                                ▼
  AMCL (map→odom) ◄────┘ map_server (static map) + keep-out filter mask
      │
      ▼
  Nav2: bt_navigator ─► planner_server (Smac Hybrid-A*, Dubins, R_min 3.2 m)
                     └► controller_server (Regulated Pure Pursuit, no rotate-in-place)
                                     │ geometry_msgs/Twist /nav/cmd_vel
                                     ▼
                     ackermann_command_adapter  (δ = atan(L·ω/v), clamped)
                                     │ AckermannDriveStamped /vehicle/ackermann_cmd_request
                                     ▼
   ┌──────────── safety_supervisor (INDEPENDENT; reads /scan, /camera, /wheel/odometry, /amcl_pose,
   │             /ultrasonic/* itself; state machine; stop zone along the steering arc)
   │                                 │ AckermannDriveStamped /vehicle/ackermann_cmd  + Bool /safety/stop_active
   │                                 ▼
   │             vehicle_interface_sim (steering rate limit, Ackermann wheel angles, electronic
   │             differential, throttle/brake actuator model, own 0.3 s command watchdog)
   │                                 │ Float64 → Gazebo joints; feedback /vehicle/{steering_angle,
   │                                 │ throttle_position, brake_position, speed_command}
   └─────────────────────────────────┘
```

## 2. Packages

| Package | Type | Contents |
|---|---|---|
| `adas_vehicle_description` | ament_cmake | `urdf/adas_golf_cart.urdf.xacro`: chassis, Ackermann knuckles, rear drive, sensor frames, Gazebo sensors and joint controllers. All values come from `config/vehicle_dimensions.yaml` and `config/sensors.yaml`. |
| `adas_gazebo_bringup` | ament_cmake | `launch/campus_sim.launch.py` (everything), `launch/mapping.launch.py` (SLAM), RViz layout, behaviour tree; installs the workspace `config/`, `maps/`, `worlds/`, `models/` |
| `adas_vehicle_control` | ament_python | `command_adapter`, `vehicle_interface_sim`, `wheel_odometry`, `keyboard_teleop`, pure `kinematics.py` |
| `adas_campus_navigation` | ament_python | `campus_geometry.py` (GeoJSON→ENU→SDF/PGM), `campus_marker_publisher`, `sensor_fault_injector`, `scenario_runner`, `scenario_metrics.py`, `route_manager` (destination, frozen original route, route version) |
| `adas_perception_bridge` | ament_python | `yolo_detector` (historic campus YOLOv8n), `ultrasonic_range_converter`, `obstacle_tracker` (LiDAR clustering + Kalman tracks + calibrated camera association) |
| `adas_safety_supervisor` | ament_python | pure `state_machine.py` and `stop_zone.py`, plus `supervisor_node`; enforces the behaviour motion restriction (lower-only) |
| `adas_interfaces` | ament_cmake (rosidl) | typed messages for tracking, routing, local planning, behaviour and the behaviour→supervisor restriction |
| `adas_behavior_planner` | ament_python | pure `local_planner.py` (swept-footprint hard constraints, cost ranking) and `decision.py` (pedestrian state machine), plus `behavior_planner_node` — restricts motion only |

The global route / local avoidance layers, the pedestrian state machine and the bypass rules are documented in
[PEDESTRIAN_AVOIDANCE.md](PEDESTRIAN_AVOIDANCE.md); the tracker in [OBSTACLE_TRACKING.md](OBSTACLE_TRACKING.md).

## 3. Key design decisions

### Vehicle and actuation
* **Ackermann, not differential drive.** Two steering knuckles are driven by `JointPositionController` (velocity mode, so it is robust to tyre contact). The vehicle interface computes ideal Ackermann inner and outer angles (`tan δ_in = L/(R−T/2)`). The rear wheels get velocity commands with an electronic differential. There is no Gazebo diff-drive or Ackermann plugin, so steering geometry and limits are explicit and testable in `kinematics.py`.
* `base_link` is at the **rear-axle centre**, where the bicycle model is exact. The Nav2 footprint is offset accordingly: x from −0.40 to +2.10 m.
* Throttle and brake are *simulated actuator positions* (0..1) with a first-order lag. Throttle is cut immediately on any stop. These are telemetry for the future drive-by-wire design, not a model of the real pedal mechanics.

### Command contract
One contract, documented in `TOPICS_AND_TF.md`. Nav2 emits a Twist (its native interface). The adapter converts it to an Ackermann request. The **supervisor gates it**, and only the gated command reaches the vehicle. A pure-rotation request (v≈0, ω≠0) is physically impossible for the cart, so it holds the previous steering angle with zero speed.

### Navigation
* **Smac Hybrid-A\*** with the `DUBIN` model (forward only), `minimum_turning_radius` 3.2 m = 1.65 m / tan 30° (2.86 m) plus 12 % margin. A unit test asserts the planner radius is never tighter than the vehicle can physically turn.
* **Regulated Pure Pursuit** with `use_rotate_to_heading: false` and `allow_reversing: false`, at a walking-pace 0.5 m/s, lookahead 1.5 m (shortened to limit corner cutting), `xy_goal_tolerance` 0.35 m. Pure pursuit still cuts the inside of junction turns: body corners overhang the road edge by up to ~0.7 m (axle centres stay within 0.2 m). A controller that tracks the footprint (e.g. MPPI with Ackermann constraints) is the next step.
* **Keep-out filter (global costmap only), graded:** road = free; a 0.6 m band just outside the road = cost 49 (non-lethal, strongly avoided); beyond = lethal for the *planner*, so paths stay on roads. A fully hard edge made the planner report "Start occupied" after a small excursion and strand the cart. It is deliberately **not** applied in the local (controller) costmap, where it is drawn through AMCL's map→odom estimate: there, about 0.3 m of localization error made RPP's collision check stop the cart at junction corners. Physical obstacles still come from the LiDAR obstacle layer and the independent supervisor, and every scenario verifies against ground truth that the cart stayed on the drivable area. The static (AMCL) map contains only LiDAR-visible structure: buildings, walls, hedges, poles, trees.
* **Behaviour tree** replans **only when the path becomes invalid or the goal changes** (periodic replanning from offset poses has no Dubins solution near goals and mid-turn), and has no Spin/BackUp: the cart cannot rotate in place, and there is no rear LiDAR coverage for blind reversing. Recovery is clear costmaps + wait.

### Localization
* EKF (`robot_localization`): wheel-encoder speed (with v_y≈0, since the vehicle is non-holonomic) and IMU yaw rate → `odom→base_footprint`.
* AMCL on the 2D scan → `map→odom`. Beam model: 60 beams, σ_hit 0.2, z_hit/z_rand 0.5/0.5. A sharper model (240 beams, z_hit 0.8) made the filter overconfident: reported σ 0.1 m while the real error was 0.9 m.
* **GNSS is published but not fused.** The world datum is a placeholder (0,0), and basic GNSS is not precise enough near buildings. When a surveyed datum and RTK exist, add `navsat_transform_node` and a second EKF in the map frame.
* **Finding:** on the first blockout, long road stretches had no LiDAR returns within the A1M8's 12 m range, so AMCL random-walked (error up to 1.6 m) and the supervisor correctly stopped the cart. Adding realistic roadside structure (hedges, lamp posts) fixed it (AMCL error ≤ 0.3 m in tests). **Real campus roads need a similar check** of LiDAR feature density.

### Perception
* `yolo_detector` loads the historic **train4** checkpoint and reads `model.names` at runtime, with thresholds from YAML. If weights or `ultralytics` are missing it publishes `UNAVAILABLE: <reason>` and the rest of the stack runs normally.
* **Domain gap:** the detector learned from real photographs. Gazebo primitives (boxes, a cylinder "pedestrian") are not expected to be classified correctly, so simulated detections say nothing about real accuracy.
* **Obstacle avoidance uses LiDAR geometry** (costmaps and the supervisor's stop zone), never 2D-box sizes.
* **Road segmentation:** no segmentation weights exist. The node publishes `/perception/road_mask` *only* if a segmentation checkpoint is supplied; nothing is faked. Bounding-box centres are **not** used for road following.

### Safety supervisor (simulation only — NOT certified)
State machine: `DISARMED → MANUAL_SIM / AUTONOMOUS_SIM → PROTECTIVE_STOP / EMERGENCY_STOP / SENSOR_FAULT`.

| Trigger | Response |
|---|---|
| start-up | DISARMED, zero speed, brake |
| operator E-stop (service or `/safety/estop_button`) | EMERGENCY_STOP, **latched**; only RESET → DISARMED; must re-arm |
| stale `/scan`, `/wheel/odometry`, `/camera` while active | SENSOR_FAULT, **latched**; RESET refused until streams are healthy; then DISARMED |
| obstacle in the stop zone (LiDAR corridor along the steering arc, length 1.2 m + 2 s·v) or front ultrasonic < 0.6 m | PROTECTIVE_STOP; resumes after 2 s clear |
| AMCL σ > 0.8 m | PROTECTIVE_STOP (`LOCALIZATION_DEGRADED`); resumes only once localization is good again (operator re-initialises) |
| no fresh drive request for 0.5 s | hold stopped (no state change) |
| simulation clock stalls 3 s (wall-clock watchdog) | stop published directly |
| supervisor itself dies | vehicle_interface_sim's own 0.3 s watchdog brakes the cart (observed during development) |

## 4. Coordinate frames
REP-103/105 are followed: `map → odom → base_footprint → base_link → {laser_frame, camera_link → camera_optical_frame, imu_link, gps_link, ultrasonic_*}`. Details are in `TOPICS_AND_TF.md`.

## 5. Campus generation pipeline
`maps/*.geojson` (LOCAL_ENU_METRES or WGS84 + datum) → `scripts/generate_campus.py` → Gazebo world SDF + `campus_map.pgm` (obstacles, for AMCL) + `keepout_mask.pgm` (non-drivable). Then `scripts/validate_map.py` checks freshness, waypoint footprints, cart-width connectivity and road widths. The generator is deterministic and never edits its input.

## 6. Defects found by the scenario tests during development (and fixed)

| # | Found by | Defect | Fix |
|---|---|---|---|
| 1 | first drive | `rclpy` raises if one logging call site uses two severities → supervisor crashed. The vehicle interface's own watchdog stopped the cart (defence in depth worked) | separate log calls per severity |
| 2 | first drive | encoder quantisation over ~3 ms joint-state intervals inflated speed (0.71 vs 0.49 m/s) | encoder ticks from joint *position*, sampled at 50 Hz |
| 3 | drive tests | AMCL random-walk on feature-poor road stretches (error 1.6 m); supervisor stopped the cart correctly | placeholder hedges/lamp posts added; AMCL alphas, beams and resample interval tuned |
| 4 | `pedestrian_crossing` run 1 | pedestrian approached to **0.02 m**: the arc stop corridor ignored an obstacle beside the swerving cart until it stepped in front (0.8 m) | steering-independent **near-field guard** (0.45 m around the front body) + **caution corridor** (±1.8 m, 4 m → 0.25 m/s). Re-run: 2.37 m clearance; standing-pedestrian case stops at 1.23 m |
| 5 | `destination_reached` run 1 | spurious `STALE:odometry` latch (0.3 s timeout vs a scheduling stall under load) | odometry timeout 0.5 s (25 message periods) |
| 6 | `pedestrian_standing` run 1 | **keep-out filter never applied**: relative topic names resolved inside each costmap namespace (`Filter mask was not received`); larger search space and a planner heartbeat loss followed | absolute `/costmap_filter_info`, `/keepout_filter_mask`; verified off-road cost = lethal; regression test added |
| 7 | `pedestrian_standing` runs 1–2 | Nav2's stock `default_server_timeout: 20` **ms** was occasionally exceeded under full load, so the BT treated the planner as failed and cleared the costmaps; each clear re-subscribes the keep-out filter and reloads the mask, which caused more timeouts (cascade: 15+ timeouts, 19 mask reloads, cart stuck 200 s) | `default_server_timeout: 1000` ms, `wait_for_service_timeout: 5000` ms; keep-out mask generated at 0.2 m (4× smaller). Re-run: 1 mask load, 0 timeouts, PASS |
| 8 | final suite, `tight_junction` | with the keep-out filter actually working, the provisional junctions' **sharp 90° inner corners** plus RPP corner cutting stopped the cart (1,300+ "collision ahead") | 6 m-radius **corner fillets** added to the placeholder junctions (real junctions are rounded); RPP lookahead 1.5 m; Hybrid-A\* cost_penalty 3.0, global inflation scaling 2.0 (stronger road-centre preference). Tried and rejected: 0.15 m planner footprint padding (planner then reported "Start occupied") |
| 9 | same | keep-out in the **local** costmap plus ~0.3 m AMCL error still blocked RPP at corners | keep-out applied in the global costmap only; new ground-truth **`stayed_on_drivable_area`** check in every scenario (axle centres within 0.3 m; body-corner overhang reported) |
| 10 | final suite, `destination_reached` | periodic replanning (every 2 s) from the cart's current pose: 1.7 m from the goal, with 0.3 m lateral offset in the 4 m dead-end lane, a forward-only Dubins planner has no feasible path ("no valid path found" ×200), so the goal aborted | behaviour tree **replans only when the path becomes invalid or the goal changes** (Nav2 `IsPathValid` + `GlobalUpdatedGoal` pattern); Smac `tolerance` 1.0 m. Re-run: PASS, 0 planning failures |
| 11 | migration audit | `adas_gazebo_bringup` imported `launch`, `launch_ros`, `ament_index_python`, `yaml` without declaring them; description tests used `yaml`/`xacro` undeclared, so `rosdep` on a clean machine would miss them | dependencies declared; guard test `tests/test_repository_hygiene.py` checks every package's imports against its `package.xml` |
| 12 | migration audit | generated reports, exported URDF and screenshots contained machine-specific absolute paths | tools write workspace-relative paths; intermediate URDF kept out of the repo; guard test rejects absolute home paths |
| 13 | `destination_reached` investigation | AMCL overconfidence (σ 0.1 m vs 0.9 m real error), no roadside structure at the SPUR-NORTH corner, hard road edges stranding the planner, and goal-tolerance stack-up (1.0–1.05 m true error) | AMCL beam model retuned; corner hedge restored; graded keep-out mask (unit-tested and verified in the live costmap); goal tolerance 0.35 m, Smac tolerance 0.25 m. 3/3 PASS afterwards (details: `test_results/investigation/destination_reached/`) |
| 14 | first CI run (Ubuntu 24.04) | `adas_gazebo_bringup` installed an empty `config/` directory that existed locally but is not tracked by git, so the install failed on a fresh checkout | entry removed; guard test checks every directory installed by a `CMakeLists.txt` contains committed files; CI green |
