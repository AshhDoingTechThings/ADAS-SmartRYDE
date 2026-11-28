# ADAS Campus Cruise — campus navigation simulator (MVP)

ROS 2 **Jazzy** + Gazebo **Harmonic** simulation of a 2-seat electric golf cart with **Ackermann steering**, simulated camera / 2D LiDAR / ultrasonics / IMU / GNSS / wheel encoders, the team's historic **campus YOLOv8n** model, Nav2 navigation, and an independent **simulation-only safety supervisor**.

> ⚠️ **PROVISIONAL — NOT AN ACCURATE VJIT MAP.** No georeferenced VJIT campus data exists yet, so the world is a clearly labelled placeholder blockout. The required map data is listed in [`MAP_DATA_REQUIRED.md`](MAP_DATA_REQUIRED.md).
> ⚠️ **Simulation only.** Nothing here drives GPIO, PWM, serial or CAN. The safety supervisor is **not** a certified safety system ([`docs/LIMITATIONS_AND_SAFETY.md`](docs/LIMITATIONS_AND_SAFETY.md)).

The historic 2024 project folder (`ADAS-Campus_Cruise`, on a read-only NTFS drive) was not modified. Its train4 checkpoint was *copied* to `assets/yolo/`.

**Location.** This workspace lives in the [ADAS-SmartRYDE](https://github.com/AshhDoingTechThings/ADAS-SmartRYDE) repository at `simulation/adas_campus_sim/` (local clone: `~/ADAS-SmartRYDE`). The repository root holds the project README and the CI workflow (`.github/workflows/ci.yml`).

---

## 1. Install (macOS Apple Silicon — what was used and tested)

ROS 2 Jazzy has no official macOS binaries, so the tested route is **RoboStack** in an isolated conda environment (no `sudo`; removable with `conda env remove -n adas_sim`).

```bash
# Miniforge (conda + mamba) must be installed:  brew install --cask miniforge
mamba create -y -n adas_sim -c conda-forge -c robostack-jazzy python=3.12 \
  ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-ackermann-msgs \
  ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
  ros-jazzy-launch-testing-ament-cmake ros-jazzy-ament-cmake-pytest \
  colcon-common-extensions compilers cmake pkg-config make ninja pytest numpy pyyaml shapely pyproj
mamba install -y -n adas_sim -c conda-forge -c robostack-jazzy ultralytics torchvision
```
Do not run two `mamba install` commands at once: the second re-links shared libraries under the first. The tested versions are listed in [`PROJECT_AUDIT.md`](PROJECT_AUDIT.md).

### Ubuntu 24.04 (reference platform for ROS 2 Jazzy) — build and tests verified in CI; Gazebo scenarios not yet run on Ubuntu
```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-xacro ros-jazzy-ackermann-msgs \
  ros-jazzy-vision-msgs python3-colcon-common-extensions python3-pytest
pip install ultralytics   # in a venv that can see /opt/ros/jazzy python packages
source /opt/ros/jazzy/setup.bash
```
On Ubuntu, skip `scripts/env.sh`'s conda part (or source `/opt/ros/jazzy/setup.bash` instead). The macOS Fast-DDS profile is not needed there.

## 2. Build

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh          # conda env + install space + macOS DDS settings
python scripts/generate_campus.py   # world + maps from maps/provisional_campus_layout.geojson (already generated)
colcon build
source scripts/env.sh          # again, to pick up the fresh install space
```

## 3. Launch the full simulation (one command)

```bash
source scripts/env.sh
ros2 launch adas_gazebo_bringup campus_sim.launch.py
```
This starts the Gazebo server and GUI (separate processes, required on macOS), spawns the golf cart at `A_BLOCK_GATE`, and brings up the ros_gz bridge, TF, all sensors, the fault-injector relay, wheel odometry, EKF, map server, keep-out filter, AMCL, Nav2 (Hybrid-A\* + RPP), the Ackermann adapter, the simulated vehicle interface, the safety supervisor, YOLO perception and RViz with the saved dashboard.

**The cart does not move until it is armed:**
```bash
ros2 service call /safety/arm_autonomous std_srvs/srv/Trigger
```
Then click **"2D Goal Pose"** in RViz, or send the A→C placeholder route:
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 70.0, y: 69.0}, orientation: {z: 0.7071, w: 0.7071}}}}"
```
E-stop / reset: `ros2 service call /safety/estop std_srvs/srv/Trigger`, then `ros2 service call /safety/reset std_srvs/srv/Trigger` and re-arm.

Useful launch arguments: `gui:=false rviz:=false` (headless), `perception:=false`, `nav:=false`, `start:=WEST_START`, `max_speed:=1.5` (speed cap in m/s for Nav2, the drive chain and the supervisor; default 0.5, maximum 3.0), `model_path:=/path/to/best.pt`.

Stop everything: `scripts/stop_sim.sh`.

### Route test (spec example)
```bash
ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=start_to_c_block
```
The scenario runner arms the cart, sends the goal, and writes `test_results/scenarios/start_to_c_block.json`.

### SLAM mapping workflow (experimentation)
```bash
ros2 launch adas_gazebo_bringup mapping.launch.py           # terminal 1
ros2 run adas_vehicle_control keyboard_teleop               # terminal 2 (w/s speed, a/d steer, space stop, e E-stop)
ros2 service call /safety/arm_manual std_srvs/srv/Trigger   # terminal 3
ros2 run nav2_map_server map_saver_cli -f maps/slam_map --ros-args -p use_sim_time:=true
```

## 4. Tests

```bash
source scripts/env.sh
scripts/validate_workspace.sh            # build + colcon test + guard tests + map + SDF + YOLO checks
scripts/run_scenario.sh lidar_loss       # one headless scenario
scripts/run_all_scenarios.sh             # all 12 scenarios -> test_results/SCENARIO_SUMMARY.md
```
Scenario definitions and pass criteria: [`docs/SIMULATION_TEST_PLAN.md`](docs/SIMULATION_TEST_PLAN.md). The latest results are in [`test_results/SCENARIO_SUMMARY.md`](test_results/SCENARIO_SUMMARY.md) and in `RESULTS.md`.

## 5. Mission Control browser dashboard

```bash
python3 -m pip install -e dashboard/backend      # once, inside the adas_sim environment
./scripts/start_dashboard.sh [--with-sim] [--dev]   # http://127.0.0.1:8765 (dev: :5173)
./scripts/stop_dashboard.sh
```
Live map, digital twin, camera/YOLO, sensors, Nav2 goals, safety controls, Scenario Lab and replay. Simulation only. See [`dashboard/README.md`](dashboard/README.md).

## 5b. RViz dashboard
Shows the static map, keep-out mask, global and local costmaps, campus labels (with the PROVISIONAL banner), the cart model, the 2D LiDAR scan, ultrasonic cones, Hybrid-A\* plan, AMCL pose and covariance, the **safety state label + stop-zone outline** above the cart, the simulated camera image and the YOLO-annotated image. Tools: *2D Pose Estimate* (`/initialpose`) and *2D Goal Pose* (`/goal_pose`).
Logs carry tags: `[SAFETY]` state changes with reasons, `[SCENARIO]` route progress, `[PERCEPTION]` model status, `[FAULT-INJECTOR]`. The live JSON status is on `ros2 topic echo /safety/status`.

## 6. Workspace layout

```text
simulation/adas_campus_sim/
├── README.md  PROJECT_AUDIT.md  MAP_DATA_REQUIRED.md  RESULTS.md
├── docs/            ARCHITECTURE, TOPICS_AND_TF, SIMULATION_TEST_PLAN, HARDWARE_BRINGUP_PLAN, LIMITATIONS_AND_SAFETY
├── config/          vehicle_dimensions, sensors, nav2_params, ekf, safety_supervisor, perception,
│                    campus_waypoints, scenarios, slam_toolbox, fastdds_udp_large_buffers.xml
├── maps/            provisional_campus_layout.geojson (single source of the blockout),
│                    campus_layout.template.geojson, provisional_map/ (generated PGM/YAML), source/ (your KML + imports)
├── worlds/          vjit_campus_provisional.sdf (generated)
├── models/          adas_golf_cart/ (exported SDF), scenario_objects/ (pedestrian, parked car, barrier)
├── assets/yolo/     copied train4/train3 checkpoints + Roboflow data.yaml files
├── src/             adas_vehicle_description, adas_gazebo_bringup, adas_vehicle_control,
│                    adas_campus_navigation, adas_perception_bridge, adas_safety_supervisor
├── scripts/         env.sh, generate_campus.py, validate_map.py, import_kml.py, inspect_yolo_checkpoint.py,
│                    validate_workspace.sh, run_scenario.sh, run_all_scenarios.sh, summarise_results.py,
│                    export_cart_sdf.sh, stop_sim.sh
├── tests/           workspace guard tests
└── test_results/    audit/, scenarios/*.json, logs/, SCENARIO_SUMMARY.md, map_validation.json
```

## 7. Replacing placeholders
* **Campus:** follow [`MAP_DATA_REQUIRED.md`](MAP_DATA_REQUIRED.md) (GeoJSON template → `generate_campus.py` → `validate_map.py`).
* **Cart:** edit `config/vehicle_dimensions.yaml`, rebuild. Keep `planner_min_turning_radius` ≥ wheelbase / tan(max steering); a test enforces this.
* **Sensors:** edit `config/sensors.yaml` (mounts, rates, noise).
* **Model:** `model_path:=...` or `config/perception.yaml`. Class names are read from the checkpoint.
