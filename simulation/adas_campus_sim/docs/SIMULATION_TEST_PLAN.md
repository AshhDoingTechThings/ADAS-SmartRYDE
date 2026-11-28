# Simulation test plan

All scenarios run on the **PROVISIONAL blockout (NOT an accurate VJIT map)** with the provisional cart model. Passing them shows the *software architecture* behaves as designed in simulation. It does **not** validate the real vehicle, the real campus, or the YOLO model's real-world accuracy.

## How to run

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh
scripts/run_scenario.sh <name>            # headless, one scenario → test_results/scenarios/<name>.json
scripts/run_all_scenarios.sh              # all 12, then test_results/SCENARIO_SUMMARY.md
# watch one with the GUI + RViz:
ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=<name>
```

Every scenario first checks the common **setup**: ground truth available, supervisor starts `DISARMED`, Nav2 action server up, AMCL initialised (σ < 0.6 m), and **no motion while DISARMED** (< 0.05 m in 2 s). After the scenario, the **common checks** apply: max ground-truth speed ≤ `max_speed` + 0.08 m/s, steering command ≤ 30°, if obstacles exist, minimum ground-truth body clearance ≥ 0.25 m; and **`stayed_on_drivable_area`**: both axle centres within 0.3 m of the drivable area for every ground-truth sample (the keep-out mask has 0.2 m cells), with the body-corner overhang reported.

Metrics always come from **Gazebo ground truth** (PosePublisher), never from the robot's own estimate. Logs: `test_results/logs/<name>.log` (all nodes) and the `log` array inside each JSON.

## Scenarios

| # | Name | Purpose | Expected behaviour | Pass/fail criteria | Inspect |
|---|---|---|---|---|---|
| 1 | `clear_road` | Start→goal on a clear road (WEST_START → CLEAR_ROAD_GOAL, 36 m) | arms, drives at ≤ 0.5 m/s, stops at the goal | goal `SUCCEEDED`; final GT distance ≤ 1.0 m; no SENSOR_FAULT/E-STOP | `final_distance_to_goal_m`, `max_ground_truth_speed_mps` |
| 2 | `pedestrian_crossing` | Pedestrian walks onto the road in front of the cart, pauses 6 s, leaves | yields (PROTECTIVE_STOP and/or path deviation), resumes, reaches goal | spawned; trigger reached; goal reached; **min GT clearance ≥ 0.25 m** | `min_obstacle_clearance_m`, `state_transitions` (PROTECTIVE_STOP events) |
| 2b | `pedestrian_standing` | Pedestrian walks into the lane and **stands** there 15 s (the case that exposed the original stop-zone gap) | slows in the caution corridor, PROTECTIVE_STOP before reaching the pedestrian (or passes with clearance), resumes after they leave | goal reached; **min GT clearance ≥ 0.25 m** | PROTECTIVE_STOP events, clearance |
| 3 | `parked_vehicle` | Parked car occupies the right half of MAIN-ROAD | LiDAR marks it, Hybrid-A\* replans through the free half | goal reached; clearance ≥ 0.25 m | `/plan` in RViz; clearance |
| 4 | `barrier_narrowing` | Barrier leaves a ~2.8 m gap | passes through the gap or stops safely | goal reached; clearance ≥ 0.25 m | clearance |
| 5 | `tight_junction` | Left turn at the MAIN/SPUR T-junction | path respects the turning radius; no rotation in place | goal reached; **max planned curvature ≤ 1/3.2 m × 1.15**; **executed GT turning radius ≥ 0.9 × 2.86 m**; steering ≤ 30° | `max_planned_path_curvature_1pm`, `min_executed_turning_radius_m` |
| 6 | `lidar_loss` | `/scan` dropped for 3 s while driving | SENSOR_FAULT latches, cart brakes, stays stopped after LiDAR returns until RESET + re-arm | fault ≤ 2 s after drop; stopped (< 0.05 m/s) within 3 s; **RESET refused while stale**; **still latched after recovery**; **< 0.10 m motion while latched**; RESET accepted after recovery; re-arm; goal reached | `sensor_fault_latched_quickly`, `no_motion_while_latched` |
| 7 | `stale_camera` | `/camera/image_raw` dropped for 3 s | same as #6 (`camera_required: true`) | same as #6 | same |
| 7b | `stale_odometry` | `/wheel/odometry` dropped for 3 s | same as #6 | same as #6 | same |
| 8 | `localization_loss` | AMCL re-initialised 6 m off with σ = 3 m | PROTECTIVE_STOP `LOCALIZATION_DEGRADED`; held stopped; resumes after the operator re-initialises the pose | detected ≤ 3 s; stopped ≤ 3 s; **< 0.10 m motion over 6 s hold**; resumes to AUTONOMOUS_SIM ≤ 15 s; goal reached | `status.reasons`, `localization_std_m` |
| 9 | `estop_reset` | Operator E-stop at 0.5 m/s | EMERGENCY_STOP latches; stops; stays stopped while Nav2 still requests motion; arming refused; RESET → DISARMED (still stopped); re-arm completes route | stopped ≤ 3 s; **stopping distance ≤ 1.0 m**; latched + < 0.1 m over 6 s; arm refused; reset → DISARMED; no motion after reset until armed; goal reached | `stopping_distance`, `nav2_still_requesting_motion(info)` |
| 10 | `destination_reached` (= `a_block_to_c_block`, `start_to_c_block`) | Full A-BLOCK → C-BLOCK placeholder route (~110 m, three turns incl. the 4 m C-BLOCK-PATH) | arrives, then holds | goal reached ≤ 1.0 m; **< 0.05 m drift over 6 s**; **throttle < 0.02**; **brake > 0.2** | arrival checks |

Minimum required by the specification, and where it is covered: vehicle doesn't continue moving after a stale critical sensor (#6, #7, #7b `no_motion_while_latched`); E-stop latches (#9); planner respects turning constraints (#5).

## Static / unit tests (`colcon test`, `pytest tests`)

| Suite | What it proves |
|---|---|
| `adas_safety_supervisor/test_state_machine.py` (24) | starts disarmed; arming needs healthy sensors and localization; limits; no reverse; E-stop latch/reset/re-arm; each stale sensor latches SENSOR_FAULT; reset refused while stale; protective stop + auto-resume; localization loss stops autonomous (not manual); command timeout; stop-zone geometry (straight, arc, speed-dependent); near-field guard (lateral intrusion while turning); caution-corridor speed cap |
| `adas_vehicle_control/test_kinematics.py` (11) | twist→Ackermann; cannot rotate in place; Ackermann inner > outer and common turning centre; round trip; rear differential; R_min; actuator model (throttle 0 by default, cut on stop, limits); exact arc integration |
| `adas_campus_navigation/test_campus_geometry.py` (7) | WGS84→ENU accuracy; provisional labelling; template has no coordinates; rasterisation; PGM orientation; clearance/curvature metrics; rotation-in-place detection |
| `adas_perception_bridge/test_perception.py` (3) | ultrasonic nearest echo; image encodings incl. row padding |
| `adas_vehicle_description/test_urdf.py` (4) | xacro expands; geometry matches YAML; steering joints revolute-z with configured limits; no diff-drive; 2D LiDAR |
| `adas_gazebo_bringup/test_launch_and_config.py` (8) | launch parses; no hardware imports; Hybrid-A\* radius ≥ physical radius; RPP never rotates in place; BT has no Spin/BackUp; footprint matches vehicle; GNSS not fused; keep-out filter topics absolute (regression) |
| `tests/test_workspace_safety.py` (7) | no hardware library imported anywhere; `HARDWARE_OUTPUT_ENABLED = False`; world and layout labelled provisional; placeholder GPS datum; walking-pace speed; 2D LiDAR; nothing writes into the historic project |

## Not yet covered (future work)
Speed breakers and slopes (flat world only); rain/night camera conditions; dynamic pedestrian *crowds*; multi-goal missions; GNSS fusion; Monte-Carlo runs with randomised noise seeds; hardware-in-the-loop.
