# Results and handoff — ADAS Campus Cruise simulation (ADAS-SmartRYDE)

Last full validation: 2026-11-28, in the repository workspace `~/ADAS-SmartRYDE/simulation/adas_campus_sim`.
Host: Apple M4 / macOS / ROS 2 Jazzy (RoboStack) / Gazebo Harmonic 8.10.0.
World: **PROVISIONAL — NOT AN ACCURATE VJIT MAP.** Vehicle: **PROVISIONAL** dimensions. Everything is simulated, and nothing here validates the real cart.

## 1. Commands executed and their results

| Command | Result |
|---|---|
| `scripts/validate_workspace.sh` | **VALIDATION PASSED** |
| ↳ `colcon build` (6 packages) | 6/6 finished |
| ↳ `colcon test` + `colcon test-result --all` | **60 tests, 0 errors, 0 failures, 0 skipped** |
| ↳ `python -m pytest tests` (workspace guard + hygiene tests) | 9 passed |
| ↳ `python scripts/validate_map.py` | all 18 checks passed |
| ↳ `gz sdf -k` world + models | Valid |
| ↳ `python scripts/inspect_yolo_checkpoint.py …train4_best.pt` | loads, task `detect`, 21 classes, names match Roboflow v3 `data.yaml`, dry inference OK |
| `scripts/run_all_scenarios.sh` (final configuration) | **12 / 12 scenarios PASS** — see §2 |

CI (GitHub Actions, Ubuntu 24.04 / ROS 2 Jazzy, container `ros:jazzy-ros-base-noble`): **passing** — rosdep install, colcon build, colcon test, guard tests, map validation, reproducible world + `gz sdf -k`, and the YOLO checkpoint job. CI caught one portability bug (an untracked empty install directory), fixed with a regression test. The Gazebo scenario suite runs locally only (see the root README).

## 2. Scenario results (final run, Gazebo ground truth)

| # | Scenario | Verdict | Key evidence |
|---|---|---|---|
| 1 | clear_road | PASS 13/13 | goal 0.34 m; max speed 0.50 m/s; on road throughout |
| 2 | pedestrian_crossing | PASS 16/16 | min clearance **2.40 m** (slowed in the caution corridor; pedestrian crossed ahead) |
| 2b | pedestrian_standing | PASS 16/16 | **PROTECTIVE_STOP** for a pedestrian standing in the lane; min clearance 1.03 m; resumed |
| 3 | parked_vehicle | PASS 15/15 | replanned around; clearance 1.50 m |
| 4 | barrier_narrowing | PASS 15/15 | passed the 2.8 m gap; clearance 1.03 m |
| 5 | tight_junction | PASS 15/15 | planned curvature 0.150 m⁻¹ (limit 0.359); executed radius 8.4 m; axle 0.0 m off road; body corner overhang 0.57 m |
| 6 | lidar_loss | PASS 21/21 | SENSOR_FAULT 0.65 s after drop; **0.00 m motion while latched**; RESET refused while stale; reset + re-arm completed |
| 7 | stale_camera | PASS 21/21 | fault 0.64 s; 0.00 m motion while latched |
| 7b | stale_odometry | PASS 21/21 | fault 0.52 s; 0.00 m motion while latched |
| 8 | localization_loss | PASS 17/17 | AMCL re-initialised 6 m off → PROTECTIVE_STOP; held; resumed after re-initialisation |
| 9 | estop_reset | PASS 22/22 | stopping distance **0.08 m** from 0.5 m/s; latched; arming refused until RESET |
| 10 | destination_reached (A-BLOCK→C-BLOCK placeholder route) | PASS 16/16 | goal 0.73 m; then 0.00 m drift, throttle 0.00, brake 0.99; axle ≤ 0.2 m off road; body corner overhang 0.72 m; peak AMCL error 0.95 m mid-route |

Per-run JSON: `test_results/scenarios/*.json`; table: `test_results/SCENARIO_SUMMARY.md`; plots: `screenshots/*_topdown.png`.

### History of `destination_reached`
* **2026-11-28 suite (before migration): FAIL.** Rear axle 0.40 m off the road edge (limit 0.3 m). The original reports are kept verbatim in `test_results/archive/2026-11-28_final_suite/`.
* **Investigation** (`test_results/investigation/destination_reached/`) found AMCL overconfidence, a corner without roadside structure, hard road edges stranding the planner, and a goal-tolerance stack-up. Fixes: AMCL beam model, corner hedge, graded keep-out mask, tighter Nav2 goal tolerances. **No scenario threshold was changed.**
* After the fixes: 3/3 dedicated reruns PASS (final distance 0.71–0.75 m), then PASS again in the final full suite (above).

## 3. Exact launch command

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh
ros2 launch adas_gazebo_bringup campus_sim.launch.py                 # full sim + RViz; then arm:
ros2 service call /safety/arm_autonomous std_srvs/srv/Trigger
ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=start_to_c_block   # route test
```

## 4. What works (verified by execution)
* Gazebo Harmonic world generated from an editable GeoJSON; Ackermann golf cart with configurable dimensions; camera, 2D LiDAR (240° useful FOV), 4 ultrasonic ranges, IMU, GNSS and wheel encoders publishing ROS 2 topics with correct frames; REP-105 TF tree.
* Wheel-encoder odometry + IMU EKF, AMCL, Nav2 Hybrid-A\* (Dubins, R_min 3.2 m) with a graded keep-out mask, Regulated Pure Pursuit, and a replan-only-if-invalid behaviour tree without spin/backup.
* Twist→Ackermann adapter; simulated steering/throttle/brake with feedback; command watchdog.
* Independent safety supervisor: arming, latched E-stop and sensor faults, stop zone along the steering arc + near-field guard, caution-corridor speed cap, localization-loss stop, sim-clock watchdog.
* Historic YOLOv8n campus model (train4) loads and runs on the simulated camera, publishing `vision_msgs/Detection2DArray`. **It produced no detections on Gazebo renderings in any recorded run** (sim-to-real domain gap; says nothing about real performance).
* **Mission Control browser dashboard** (2026-11-28, macOS, headless Gazebo): 10/10 live integration checks ([`test_results/dashboard/live_integration.json`](test_results/dashboard/live_integration.json)). Covered: ROS connection, live telemetry, the map served from the same files `map_server` loads, LiDAR in the `map` frame, camera availability, a truthful empty YOLO result, supervisor state, a Nav2 goal with feedback, E-stop with re-arm refused, and an explicit disconnected state. A dashboard-started `clear_road` scenario passed 13/13 checks. Details: [`dashboard/README.md`](dashboard/README.md).

## 5. Still mocked, provisional or open
* **Campus geometry is a placeholder**, including corner fillets, hedges and lamp posts added so 2D-LiDAR localisation and Ackermann turns work.
* **Vehicle parameters, sensor mounts, noise, beam widths, actuator dynamics:** placeholders.
* **Localization:** peak AMCL error ~0.6–1.0 m in feature-poor stretches, even though all safety checks pass.
* **Junction body-corner overhang** up to ~0.7 m (Regulated Pure Pursuit corner cutting); axle centres stay within 0.2 m.
* No road-segmentation model; large YOLO sim-to-real domain gap.
* GNSS published but not fused (placeholder datum).
* **No validated real-hardware actuator control. No GPIO/throttle/brake/steering output exists or may be enabled.** The safety supervisor is **not** a certified safety system.
* The Gazebo scenario suite has run only on macOS; on Ubuntu only build + tests (CI) have run. Jetson untested.

## 6. Campus data needed
See `MAP_DATA_REQUIRED.md` (georeferenced orthophoto or site plan, ≥ 4 RTK/DGPS control points, road widths, building footprints, real A-/C-BLOCK entrances).

## 7. Hardware measurements needed before real-vehicle integration
See `docs/HARDWARE_BRINGUP_PLAN.md` §2 (wheelbase, tracks, wheel radius, mass/CoM, steering ratio and torque, pedal forces and travel, traction system, braking distances). Fit an independent hardware safety layer first.
