# Topics, services and TF

All nodes use `use_sim_time: true`, with the clock coming from Gazebo via `/clock`.

## TF tree (REP-105)

```text
map                         (AMCL: map → odom)
└── odom                    (robot_localization EKF: odom → base_footprint)
    └── base_footprint      ground point under the rear-axle centre
        └── base_link       rear-axle centre at wheel height (z = 0.23 m)    [robot_state_publisher]
            ├── front_left_steer_link → front_left_wheel_link     (revolute z → continuous y)
            ├── front_right_steer_link → front_right_wheel_link
            ├── rear_left_wheel_link, rear_right_wheel_link       (continuous y)
            ├── laser_frame             (x 2.10, z_ground 0.60)
            ├── camera_link             (x 1.45, z_ground 1.60, pitch 8° down)
            │   └── camera_optical_frame (z forward, x right, y down)
            ├── imu_link                (x 0.80)
            ├── gps_link                (roof, z_ground 1.93)
            ├── ultrasonic_front_left   (±30° yaw), ultrasonic_front_center, ultrasonic_front_right
            └── ultrasonic_rear         (yaw 180°)
```
All mount poses are placeholders from `config/sensors.yaml`.

## Sensor topics (simulated — not real hardware data)

| Topic | Type | Frame | Rate | Notes |
|---|---|---|---|---|
| `/scan` | sensor_msgs/LaserScan | `laser_frame` | 5.5 Hz | 2D, 480 beams over ±120° (rear sector occluded by the body), 0.15–12 m, σ 1 cm. Relayed from `/sim/scan_raw` by the fault injector |
| `/camera/image_raw` | sensor_msgs/Image (rgb8 640×480) | `camera_optical_frame` | 10 Hz | relayed from `/sim/camera/image_raw` |
| `/camera/camera_info` | sensor_msgs/CameraInfo | `camera_optical_frame` | 10 Hz | |
| `/imu/data` | sensor_msgs/Imu | `imu_link` | 100 Hz (sim ~75–100) | gyro/accel noise + bias placeholders |
| `/gps/fix` | sensor_msgs/NavSatFix | `gps_link` | 5 Hz | **placeholder datum lat 0 / lon 0**; not fused |
| `/ultrasonic/<name>` | sensor_msgs/Range (ULTRASOUND) | `<name>` | 10 Hz | min echo of a 30° cone, 0.03–4.5 m; `+inf` = no echo |
| `/joint_states` | sensor_msgs/JointState | — | physics rate | wheel and steering joints |
| `/wheel/odometry` | nav_msgs/Odometry | `odom` → `base_footprint` | 50 Hz | encoder ticks (1024/rev) from joint positions; relayed from `/wheel/odometry_raw` |
| `/odometry/filtered` | nav_msgs/Odometry | `odom` → `base_footprint` | 30 Hz | EKF output |
| `/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | `map` | on update | |
| `/sim/ground_truth/poses` | tf2_msgs/TFMessage | world | 20 Hz | **evaluation only** (scenario runner); never used by the autonomy stack |

## Command chain (the single command contract)

| Step | Topic | Type | Producer → consumer |
|---|---|---|---|
| 1 | `/nav/cmd_vel` | geometry_msgs/Twist | Nav2 controller_server → ackermann_command_adapter |
| 2 | `/vehicle/ackermann_cmd_request` | ackermann_msgs/AckermannDriveStamped | adapter → safety_supervisor |
| 2b | `/manual/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | keyboard_teleop → safety_supervisor (MANUAL_SIM only) |
| 3 | `/vehicle/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | **safety_supervisor (gated)** → vehicle_interface_sim |
| 3b | `/safety/stop_active` | std_msgs/Bool | supervisor → vehicle_interface_sim (brake = 1, throttle = 0) |
| 4 | `/model/adas_golf_cart/{front_left,front_right}_steer/cmd_pos` | std_msgs/Float64 [rad] | vehicle_interface_sim → bridge → Gazebo |
| 4 | `/model/adas_golf_cart/{rear_left,rear_right}_wheel/cmd_vel` | std_msgs/Float64 [rad/s] | vehicle_interface_sim → bridge → Gazebo |

`speed` is in m/s (≥ 0 unless `allow_reverse`), and `steering_angle` is the bicycle-model angle in rad (positive = left).

## Vehicle feedback

| Topic | Type | Meaning |
|---|---|---|
| `/vehicle/steering_angle` | std_msgs/Float32 | measured bicycle-equivalent angle from the knuckle joints [rad] |
| `/vehicle/steering_command` | std_msgs/Float32 | rate-limited commanded angle [rad] |
| `/vehicle/throttle_position` | std_msgs/Float32 | simulated actuator 0..1 (defaults to 0) |
| `/vehicle/brake_position` | std_msgs/Float32 | simulated actuator 0..1 |
| `/vehicle/speed_command` | std_msgs/Float32 | rate-limited speed actually sent to the traction joints |

## Safety

| Name | Type | |
|---|---|---|
| `/safety/state` | std_msgs/String (transient local) | one of `DISARMED, MANUAL_SIM, AUTONOMOUS_SIM, PROTECTIVE_STOP, EMERGENCY_STOP, SENSOR_FAULT` |
| `/safety/status` | std_msgs/String (JSON, 2 Hz) | state, reasons, sensor ages, obstacle distance, AMCL σ, speeds |
| `/safety/markers` | visualization_msgs/MarkerArray | state label above the cart + stop-zone outline (RViz) |
| `/safety/estop_button` | std_msgs/Bool | `true` latches the E-stop (emulates a latching button) |
| `/safety/arm_autonomous`, `/safety/arm_manual`, `/safety/disarm`, `/safety/estop`, `/safety/reset` | std_srvs/Trigger | operator commands |

## Perception

| Topic | Type | |
|---|---|---|
| `/perception/detections` | vision_msgs/Detection2DArray | header = image header (stamp + `camera_optical_frame`); `class_id` = class **name** from `model.names` |
| `/perception/image_annotated` | sensor_msgs/Image | YOLO boxes drawn |
| `/perception/status` | std_msgs/String (JSON, transient local) | availability, reason, class list, inference time, counts |
| `/perception/road_mask` | sensor_msgs/Image mono8 | **only** published if a segmentation checkpoint is supplied (none exists today) |

## Tracking, route and behaviour layers

Full table and QoS in [PEDESTRIAN_AVOIDANCE.md §8](PEDESTRIAN_AVOIDANCE.md#8-ros-2-interfaces).

| Topic | Type | Publisher → subscriber |
|---|---|---|
| `/perception/tracked_obstacles` | adas_interfaces/TrackedObstacleArray | obstacle_tracker → behavior_planner, dashboard |
| `/perception/semantic_detections` | vision_msgs/Detection2DArray | SIMULATION-ONLY Gazebo boundingbox camera (via fault injector) → obstacle_tracker |
| `/route/state`, `/route/original_path` | adas_interfaces/RouteState, nav_msgs/Path | route_manager → behavior_planner, dashboard, RViz |
| `/behavior/state`, `/behavior/local_plan` | adas_interfaces/BehaviorState, LocalPlan | behavior_planner → dashboard, scenario runner |
| `/behavior/motion_restriction` | adas_interfaces/MotionRestriction | behavior_planner → safety_supervisor (can only lower speed; stale → hold) |
| `/speed_limit` | nav2_msgs/SpeedLimit | behavior_planner → controller_server |
| `/behavior/keepout_mask` | nav_msgs/OccupancyGrid | behavior_planner → global costmap `behavior_keepout_filter` |

## Mission Control dashboard

The browser dashboard's backend (`dashboard/backend`, node `adas_dashboard_gateway`) subscribes to the topics above as listed in [`config/dashboard_topics.yaml`](../config/dashboard_topics.yaml). It also reads `/navigate_to_pose/_action/{feedback,status}`, `/diagnostics` and `/clock`, and looks up TF `map→base_footprint` / `map→laser_frame`. It has **no publishers**. Its only write paths are `/safety/{arm_autonomous,disarm,estop,reset}` (Trigger) and the `/navigate_to_pose` action. See [`dashboard/README.md`](../dashboard/README.md).

## Test tooling

| Name | Type | |
|---|---|---|
| `/fault_injector/drop_scan`, `drop_camera`, `drop_odometry`, `drop_semantic` | std_srvs/SetBool | `true` stops relaying that stream |
| `/model/pedestrian_1/cmd_vel` | geometry_msgs/Twist | moves the scenario pedestrian |
| `/campus/markers` | visualization_msgs/MarkerArray | campus outlines, names, waypoints, "PROVISIONAL — NOT AN ACCURATE VJIT MAP" banner |
