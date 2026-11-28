# ADAS-SmartRYDE

Autonomous campus navigation for a low-speed, 2-seat electric golf cart, developed simulation-first.

> **Status: simulation MVP, not a certified autonomous vehicle.** Nothing in this repository is ready for real-world autonomous driving. No GPIO, throttle, brake or steering-motor output exists or may be enabled here. See [Safety limitations](#safety-limitations).

ADAS-SmartRYDE (originally *ADAS Campus Cruise*) aims to convert a small electric golf cart into a research prototype that can drive between campus buildings (for example, from A-BLOCK to C-BLOCK) on roads without reliable lane markings, while handling pedestrians, parked vehicles, barriers and sensor faults. The team's 2024 work produced a campus-specific YOLOv8 detector. This repository adds a complete ROS 2 / Gazebo simulation for testing the navigation and safety architecture *before* the vehicle is bought or modified.

## Architecture

```text
 Gazebo Harmonic (provisional campus world, Ackermann golf cart)
   sensors: 2D LiDAR (RPLIDAR A1M8 model) · camera (IMX477 model) · 4× ultrasonic · IMU · GNSS · wheel encoders
        │ ros_gz_bridge
        ▼
 wheel odometry + IMU ──► robot_localization EKF (odom→base_footprint)
 2D LiDAR + static map ──► AMCL (map→odom)
 campus YOLOv8 model ──► vision_msgs detections (perception only; obstacle avoidance is LiDAR-based)
        ▼
 Nav2: Smac Hybrid-A* (Dubins, R_min 3.2 m, keep-out mask) + Regulated Pure Pursuit (no rotate-in-place)
        │ /nav/cmd_vel (Twist)
        ▼
 Ackermann command adapter ──► SAFETY SUPERVISOR (independent, simulation-only)
        │ gated /vehicle/ackermann_cmd           states: DISARMED · MANUAL_SIM · AUTONOMOUS_SIM ·
        ▼                                         PROTECTIVE_STOP · EMERGENCY_STOP (latched) · SENSOR_FAULT (latched)
 simulated steering / throttle / brake interface ──► Gazebo joints (never real hardware)
```
An optional browser operator dashboard, **Mission Control**, sits beside RViz and talks to this stack only through ROS topics, the supervisor's Trigger services and Nav2's `NavigateToPose` action (see [below](#mission-control-dashboard)).

Details: [`simulation/adas_campus_sim/docs/ARCHITECTURE.md`](simulation/adas_campus_sim/docs/ARCHITECTURE.md) · topics and TF: [`docs/TOPICS_AND_TF.md`](simulation/adas_campus_sim/docs/TOPICS_AND_TF.md).

## Technology stack

| Component | Version used |
|---|---|
| ROS 2 | Jazzy |
| Gazebo | Harmonic (Gazebo Sim 8) via `ros_gz` |
| Navigation | Nav2 (Smac Hybrid-A\*, Regulated Pure Pursuit, AMCL, keep-out filter), `robot_localization`, `slam_toolbox` |
| Visualisation | RViz2 (saved layout); **Mission Control** browser dashboard (React 19, Vite, TypeScript, Tailwind CSS 4, Three.js, FastAPI + rclpy) |
| Perception | Ultralytics YOLOv8n (historic campus model, 21 classes) |
| Languages | Python (`rclpy`), CMake/ament for description and bringup packages |

**Tested platforms.** The full stack (Gazebo, Nav2, all scenarios) was developed and run on **macOS (Apple Silicon) with RoboStack**. On **Ubuntu 24.04 + ROS 2 Jazzy**, the build, unit/static tests and offline validators run in GitHub Actions (see CI below); the Gazebo scenario suite has **not** been run on Ubuntu. **Jetson Orin Nano and real hardware have not been tested.**

## Repository layout

```text
ADAS-SmartRYDE/
├── .github/workflows/ci.yml        GitHub Actions: build + tests on ROS 2 Jazzy / Ubuntu 24.04
├── README.md                       this file
└── simulation/adas_campus_sim/     colcon workspace (detailed README inside)
    ├── src/                        6 ROS 2 packages
    │   ├── adas_vehicle_description   Ackermann golf-cart URDF/xacro + Gazebo sensors
    │   ├── adas_gazebo_bringup        launch files, bridge, RViz layout, behaviour tree
    │   ├── adas_vehicle_control       Nav2→Ackermann adapter, simulated actuators, wheel odometry, teleop
    │   ├── adas_campus_navigation     campus geometry/map tools, fault injector, scenario runner
    │   ├── adas_perception_bridge     YOLO detector node, ultrasonic Range conversion
    │   └── adas_safety_supervisor     simulation-only safety state machine
    ├── config/                     vehicle, sensors, Nav2, EKF, safety, perception, waypoints, scenarios
    ├── maps/                       provisional campus GeoJSON (single source), template, generated maps
    ├── worlds/ models/             generated Gazebo world, golf-cart SDF, scenario objects
    ├── assets/yolo/                historic campus YOLOv8n checkpoints + Roboflow dataset YAML
    ├── dashboard/                  Mission Control: backend/ (FastAPI + rclpy), frontend/ (React + Vite)
    ├── scripts/                    env setup, map generation/validation, scenario runners, dashboard launcher, tools
    ├── tests/                      workspace guard tests
    ├── docs/                       architecture, topics/TF, test plan, hardware bring-up, limitations
    ├── screenshots/                RViz / Gazebo captures and per-scenario top-down plots
    └── test_results/               scenario JSON reports, summary, map validation, YOLO audit, archive
```

## Quick start

All commands run from the simulation workspace:

```bash
git clone https://github.com/AshhDoingTechThings/ADAS-SmartRYDE.git ~/ADAS-SmartRYDE
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
```

**Install** (macOS / RoboStack, tested): follow [`simulation/adas_campus_sim/README.md` §1](simulation/adas_campus_sim/README.md) to create the `adas_sim` conda environment. On Ubuntu 24.04, install ROS 2 Jazzy and run `rosdep install --from-paths src --ignore-src -y`, plus `pip install ultralytics` for perception (the Ubuntu install has been verified for build and tests only).

**Build**
```bash
source scripts/env.sh          # macOS/RoboStack. On Ubuntu: source /opt/ros/jazzy/setup.bash
colcon build
source scripts/env.sh          # picks up install/ (Ubuntu: source install/setup.bash)
```

**Launch** (Gazebo + RViz + full stack; the cart stays still until armed)
```bash
ros2 launch adas_gazebo_bringup campus_sim.launch.py
ros2 service call /safety/arm_autonomous std_srvs/srv/Trigger
# then "2D Goal Pose" in RViz, or the placeholder A→C route test:
ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=start_to_c_block
```

**Test**
```bash
scripts/validate_workspace.sh       # build, colcon test, guard tests, map/SDF/YOLO checks
scripts/run_scenario.sh lidar_loss  # one headless Gazebo scenario
scripts/run_all_scenarios.sh        # all 12 scenarios -> test_results/SCENARIO_SUMMARY.md
```

## Mission Control dashboard

![ADAS-SmartRYDE Mission Control: live campus map with Nav2 plan and LiDAR, camera, YOLO and safety panels](simulation/adas_campus_sim/screenshots/dashboard/01_mission_control.png)

A browser operator interface for the running simulation: campus map with the live cart pose, Nav2 plan and LiDAR returns; a Three.js digital twin; camera and YOLO results; vehicle, IMU, GNSS, ultrasonic and stream-health diagnostics; Nav2 goal selection; safety supervisor controls with a confirmed E-stop; a Scenario Lab that runs and inspects the existing scenarios; a clearly labelled replay mode for recorded reports; and a Campus Reference page with the real 2024 VJIT campus photos and the YOLO model's training metrics. **It is simulation only:** it has no ROS publishers and its only write paths are the supervisor's Trigger services and `NavigateToPose`.

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh
python3 -m pip install -e dashboard/backend      # once
./scripts/start_dashboard.sh --with-sim          # simulator + dashboard -> http://127.0.0.1:8765
./scripts/stop_dashboard.sh
```

Documentation (architecture, ROS mapping, API, tests, failure modes): [`simulation/adas_campus_sim/dashboard/README.md`](simulation/adas_campus_sim/dashboard/README.md). Screenshots of all views: [`screenshots/dashboard/`](simulation/adas_campus_sim/screenshots/dashboard/).

## Validation status

See [`simulation/adas_campus_sim/RESULTS.md`](simulation/adas_campus_sim/RESULTS.md) for the full, dated results and [`test_results/SCENARIO_SUMMARY.md`](simulation/adas_campus_sim/test_results/SCENARIO_SUMMARY.md) for the latest scenario table.

Latest local validation (macOS, 2026-11-28, final configuration):

| Check | Result |
|---|---|
| `colcon build` (6 packages) | pass |
| `colcon test` | 60 tests, 0 failures |
| Workspace guard + hygiene tests | 9 passed |
| Map validation (18 checks) / SDF validation | pass / valid |
| YOLO checkpoint (21 classes, names match dataset YAML, dry inference) | pass |
| Mission Control backend / frontend unit tests | 155 pytest (incl. 5 rclpy) / 41 Vitest, plus 3 Playwright smoke tests |
| Real-world YOLO validation (Phase 3) | **No independent ground truth yet → metrics NOT AVAILABLE**; qualitative baseline on 19 scanned VJIT photos: 3 detections at 0.40, people missed ([`test_results/real_world_yolo/`](simulation/adas_campus_sim/test_results/real_world_yolo/README.md)) |
| Mission Control live integration (headless Gazebo) | 10 / 10 checks ([`test_results/dashboard/live_integration.json`](simulation/adas_campus_sim/test_results/dashboard/live_integration.json)) |
| Gazebo scenario suite | **12 / 12 pass** (clear road, pedestrian crossing, standing pedestrian, parked vehicle, barrier, tight junction, LiDAR/camera/odometry loss, localization loss, E-stop, full A→C route) |

The full-route `destination_reached` scenario **failed in the earlier 2026-11-28 suite** (rear axle 0.40 m off the road). It passes after the fixes described in [`test_results/investigation/destination_reached/`](simulation/adas_campus_sim/test_results/investigation/destination_reached/). The original failing report is archived unchanged.

## Safety limitations

1. **The VJIT campus map is provisional**, not an accurate surveyed map. Roads, buildings and names are placeholders ([`MAP_DATA_REQUIRED.md`](simulation/adas_campus_sim/MAP_DATA_REQUIRED.md) lists what is needed).
2. **Golf-cart dimensions and several sensor parameters are placeholders** until the donor cart is measured.
3. **The full A-BLOCK→C-BLOCK `destination_reached` scenario failed in the 2026-11-28 suite** (rear axle 0.40 m off the road edge). Its current status is described above and in `RESULTS.md`; the original failing report is archived in `test_results/archive/`.
4. **Junction body-corner overhang** remains a path-following limitation of Regulated Pure Pursuit.
5. **The YOLO checkpoint loads and runs, but produced no useful detections on the simple Gazebo-rendered objects** (sim-to-real domain gap). This says nothing about real-world accuracy.
6. **There is no validated real-hardware actuator-control implementation.**
7. **No GPIO, throttle, brake or steering-motor output may be enabled by this project.** It is enforced by tests (no hardware libraries may be imported; `HARDWARE_OUTPUT_ENABLED = False`).
8. The safety supervisor is a software state machine for simulation. **It is not a certified safety system.**

Full list: [`docs/LIMITATIONS_AND_SAFETY.md`](simulation/adas_campus_sim/docs/LIMITATIONS_AND_SAFETY.md). Real-vehicle steps: [`docs/HARDWARE_BRINGUP_PLAN.md`](simulation/adas_campus_sim/docs/HARDWARE_BRINGUP_PLAN.md).

## Continuous integration

[`.github/workflows/ci.yml`](.github/workflows/ci.yml) runs on every push and pull request:
- **`ros2-build-test`** (container `ros:jazzy-ros-base-noble`): `rosdep install`, `colcon build`, `colcon test`, workspace guard tests, map validation, reproducible-world check and `gz sdf -k` validation.
  It also runs the dashboard backend's rclpy tests (real gateway, private ROS domain, no simulator).
- **`yolo-checkpoint`**: CPU PyTorch + Ultralytics; checks that the campus checkpoint loads, its class names match the dataset YAML, and a dry inference runs.
- **`dashboard-frontend`**: `npm ci`, TypeScript type check, ESLint, Vitest unit tests and the production build.
- **`dashboard-backend`**: ruff, mypy (strict) and pytest in a plain Python 3.12 environment (ROS-disconnected mode).
- **`perception-validation`**: ruff and unit tests of the real-world YOLO validation tools, plus a check that committed results never report metrics without ground truth.

**Not run in CI:** the Gazebo scenario suite, the dashboard's live integration check and the Playwright browser tests (they need a running simulator). It needs GPU-rendered sensors and about 45 minutes of simulated driving, which GitHub-hosted runners can't provide reliably. Run it locally with `scripts/run_all_scenarios.sh`.

## Roadmap

1. Replace the provisional campus with surveyed VJIT data (orthophoto or site plan + GNSS control points).
2. Measure the donor cart and replace placeholder vehicle/sensor parameters.
3. Footprint-aware path tracking (e.g. MPPI with Ackermann constraints) to remove junction corner overhang; more robust 2D-LiDAR localization (or GNSS/RTK fusion once a surveyed datum exists).
4. Re-validate perception on real IMX477 footage; train a road-segmentation model for lane-free road following.
5. Independent hardware safety layer (hard-wired E-stop, mechanical brake, MCU watchdog), then bench tests on the Jetson Orin Nano. No vehicle actuation before a qualified safety review.

## License

No project license has been selected yet. Until one is added, all rights are reserved by the authors. The Roboflow dataset metadata in `assets/yolo/` declares CC BY 4.0 for the dataset itself.
