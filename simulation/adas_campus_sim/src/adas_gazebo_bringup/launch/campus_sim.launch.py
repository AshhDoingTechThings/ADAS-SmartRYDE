"""ADAS Campus Cruise - complete simulation bring-up (ROS 2 Jazzy + Gazebo Harmonic).

    ros2 launch adas_gazebo_bringup campus_sim.launch.py [scenario:=<name>] [gui:=true] [rviz:=true]
                                                         [nav:=true] [perception:=true] [slam:=false]

SIMULATION ONLY: nothing in this launch imports or drives GPIO/PWM/serial/CAN.
The world is the PROVISIONAL blockout - NOT an accurate VJIT map.

Arguments
  scenario     none | clear_road | pedestrian_crossing | parked_vehicle | barrier_narrowing |
               tight_junction | lidar_loss | stale_camera | stale_odometry | localization_loss |
               estop_reset | destination_reached (alias a_block_to_c_block / start_to_c_block)
  gui          start the Gazebo GUI client (separate process; required on macOS)
  rviz         start RViz2 with the saved dashboard layout
  nav          start AMCL + Nav2 (false = sensors/vehicle/safety only)
  slam         start slam_toolbox mapping instead of map_server + AMCL (implies nav:=false)
  perception   start the YOLO perception bridge (degrades gracefully if weights are missing)
  behavior     start the obstacle tracker, route manager and pedestrian-aware behaviour planner
               (default true with nav). The behaviour layer only RESTRICTS motion; when it runs the
               supervisor requires its restriction (stale -> hold).
  model_path   YOLO checkpoint (default: assets/yolo/campus_yolov8n_train4_best.pt)
  start        waypoint name for scenario:=none (default A_BLOCK_GATE)
  results_dir  where scenario JSON reports are written
  max_speed    speed cap in m/s for the whole drive chain - Nav2 controller target speed,
               command adapter, simulated vehicle interface and safety supervisor
               (default: max_speed in vehicle_dimensions.yaml; never above hard_max_speed)
"""
from __future__ import annotations

import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD_NAME = "campus_provisional"
MODEL_NAME = "adas_golf_cart"


def _truthy(v: str) -> bool:
    return str(v).lower() in ("1", "true", "yes", "on")


def _bridge_config(world: str) -> str:
    """Write the ros_gz_bridge YAML (generated so the world name stays consistent)."""
    m = f"/model/{MODEL_NAME}"
    entries = [
        ("/clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock", "GZ_TO_ROS"),
        ("/sim/scan_raw", "/sim/scan_raw", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS"),
        ("/sim/camera/image_raw", "/sim/camera/image_raw", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS"),
        ("/camera/camera_info", "/sim/camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", "GZ_TO_ROS"),
        ("/imu/data", "/sim/imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
        ("/gps/fix", "/sim/gps", "sensor_msgs/msg/NavSatFix", "gz.msgs.NavSat", "GZ_TO_ROS"),
        ("/joint_states", f"{m}/joint_states", "sensor_msgs/msg/JointState", "gz.msgs.Model", "GZ_TO_ROS"),
        # Ground truth (evaluation only): PosePublisher on the cart and on scenario pedestrians
        ("/sim/ground_truth/poses", f"{m}/pose", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", "GZ_TO_ROS"),
        ("/sim/ground_truth/poses", "/model/pedestrian_1/pose", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V",
         "GZ_TO_ROS"),
        ("/sim/ground_truth/poses", "/model/pedestrian_2/pose", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V",
         "GZ_TO_ROS"),
        ("/sim/ground_truth/poses", "/model/oncoming_vehicle_1/pose", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V",
         "GZ_TO_ROS"),
        # SIMULATION-ONLY semantic camera (boundingbox_camera) -> relayed by the fault injector
        ("/sim/semantic/detections_raw", "/sim/semantic/boxes", "vision_msgs/msg/Detection2DArray",
         "gz.msgs.AnnotatedAxisAligned2DBox_V", "GZ_TO_ROS"),
    ]
    for us in ("ultrasonic_front_left", "ultrasonic_front_center", "ultrasonic_front_right", "ultrasonic_rear"):
        entries.append((f"/sim/ultrasonic/{us}", f"/sim/ultrasonic/{us}", "sensor_msgs/msg/LaserScan",
                        "gz.msgs.LaserScan", "GZ_TO_ROS"))
    for joint, kind in (("front_left_steer", "cmd_pos"), ("front_right_steer", "cmd_pos"),
                        ("rear_left_wheel", "cmd_vel"), ("rear_right_wheel", "cmd_vel")):
        t = f"{m}/{joint}/{kind}"
        entries.append((t, t, "std_msgs/msg/Float64", "gz.msgs.Double", "ROS_TO_GZ"))
    for mover in ("pedestrian_1", "pedestrian_2", "oncoming_vehicle_1"):
        entries.append((f"/model/{mover}/cmd_vel", f"/model/{mover}/cmd_vel", "geometry_msgs/msg/Twist",
                        "gz.msgs.Twist", "ROS_TO_GZ"))
    cfg = [{"ros_topic_name": r, "gz_topic_name": g, "ros_type_name": rt, "gz_type_name": gt, "direction": d}
           for r, g, rt, gt, d in entries]
    fd, path = tempfile.mkstemp(prefix="adas_bridge_", suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(cfg, fh)
    return path


def _setup(context, *args, **kwargs):
    share = Path(get_package_share_directory("adas_gazebo_bringup"))
    desc_share = Path(get_package_share_directory("adas_vehicle_description"))
    cfg_dir = share / "ws_config"
    ws_root = Path(os.environ.get("ADAS_SIM_WS", str(share.parents[3])))  # <ws>/install/<pkg>/share/<pkg>
    get = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731

    scenario = get("scenario")
    gui, rviz, perception = _truthy(get("gui")), _truthy(get("rviz")), _truthy(get("perception"))
    slam = _truthy(get("slam"))
    nav = _truthy(get("nav")) and not slam
    behavior = _truthy(get("behavior")) and nav
    results_dir = get("results_dir") or str(ws_root / "test_results" / "scenarios")
    model_path = get("model_path") or str(ws_root / "assets" / "yolo" / "campus_yolov8n_train4_best.pt")

    vehicle_cfg = cfg_dir / "vehicle_dimensions.yaml"
    sensor_cfg = cfg_dir / "sensors.yaml"
    vehicle = yaml.safe_load(vehicle_cfg.read_text())["vehicle"]
    max_speed = float(get("max_speed") or vehicle["max_speed"])
    if not 0.0 < max_speed <= float(vehicle["hard_max_speed"]):
        raise RuntimeError(f"max_speed:={max_speed} must be > 0 and <= hard_max_speed "
                           f"({vehicle['hard_max_speed']} m/s in vehicle_dimensions.yaml)")
    waypoints = yaml.safe_load((cfg_dir / "campus_waypoints.yaml").read_text())
    scen = yaml.safe_load((cfg_dir / "scenarios.yaml").read_text())

    # ---- spawn pose: from the scenario route, or the 'start' waypoint
    if scenario != "none":
        key = scen.get("aliases", {}).get(scenario, scenario)
        if key not in scen["scenarios"]:
            raise RuntimeError(f"unknown scenario '{scenario}'. Known: {sorted(scen['scenarios'])}")
        route = scen["scenarios"][key]["route"]
        if isinstance(route, str):
            route = waypoints["routes"][route]
        start = route["start"]
        start = waypoints["waypoints"][start] if isinstance(start, str) else start
    else:
        start = waypoints["waypoints"][get("start")]
    sx, sy, syaw = float(start["x"]), float(start["y"]), float(start.get("yaw", 0.0))

    world_file = share / "worlds" / "vjit_campus_provisional.sdf"
    import xacro
    robot_description = xacro.process_file(
        str(desc_share / "urdf" / "adas_golf_cart.urdf.xacro"),
        mappings={"vehicle_config": str(desc_share / "config" / "vehicle_dimensions.yaml"),
                  "sensor_config": str(desc_share / "config" / "sensors.yaml")}).toxml()

    sim = {"use_sim_time": True}
    actions = [
        LogInfo(msg=f"[BRINGUP] PROVISIONAL campus (NOT an accurate VJIT map). scenario={scenario} "
                    f"spawn=({sx:.1f},{sy:.1f},{syaw:.2f}) max_speed={max_speed} m/s gui={gui} rviz={rviz} "
                    f"nav={nav} slam={slam} perception={perception} behavior={behavior}"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "-v", "2", str(world_file)], name="gz_server", output="screen"),
    ]
    if gui:
        actions.append(TimerAction(period=3.0, actions=[
            ExecuteProcess(cmd=["gz", "sim", "-g", "-v", "1"], name="gz_gui", output="log")]))

    actions += [
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True, "publish_frequency": 30.0}],
             output="log"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
             parameters=[{"config_file": _bridge_config(WORLD_NAME), "use_sim_time": True,
                          "expand_gz_topic_names": False}], output="log"),
        TimerAction(period=4.0, actions=[Node(
            package="ros_gz_sim", executable="create", name="spawn_cart", output="log",
            arguments=["-world", WORLD_NAME, "-name", MODEL_NAME, "-topic", "robot_description",
                       "-x", f"{sx}", "-y", f"{sy}", "-z", f"{vehicle.get('spawn_z', 0.05)}", "-Y", f"{syaw}"])]),
        Node(package="adas_campus_navigation", executable="sensor_fault_injector", name="sensor_fault_injector",
             parameters=[sim, {"streams": ["scan", "odometry", "semantic"]}], output="screen",
             respawn=True, respawn_delay=0.5),
        # camera images (~0.9 MB at 10 Hz) relayed by a separate process (transport isolation on macOS UDP DDS)
        Node(package="adas_campus_navigation", executable="sensor_fault_injector", name="sensor_fault_injector_camera",
             parameters=[sim, {"streams": ["camera"]}], output="screen", respawn=True, respawn_delay=0.5),
        Node(package="adas_perception_bridge", executable="ultrasonic_range_converter",
             name="ultrasonic_range_converter", parameters=[sim, {"sensor_config_file": str(sensor_cfg)}], output="log"),
        Node(package="adas_vehicle_control", executable="wheel_odometry", name="wheel_odometry",
             parameters=[sim, {"vehicle_config_file": str(vehicle_cfg), "sensor_config_file": str(sensor_cfg)}],
             output="log"),
        Node(package="adas_vehicle_control", executable="vehicle_interface_sim", name="vehicle_interface_sim",
             parameters=[sim, {"vehicle_config_file": str(vehicle_cfg), "max_speed": max_speed}], output="screen"),
        Node(package="adas_vehicle_control", executable="command_adapter", name="ackermann_command_adapter",
             parameters=[sim, {"vehicle_config_file": str(vehicle_cfg), "max_speed": max_speed}], output="log"),
        Node(package="adas_safety_supervisor", executable="safety_supervisor", name="safety_supervisor",
             parameters=[str(cfg_dir / "safety_supervisor.yaml"),
                         {"sensor_config_file": str(sensor_cfg), "max_speed": max_speed,
                          "camera_required": True, "behavior_restriction_required": behavior}], output="screen"),
        Node(package="adas_campus_navigation", executable="campus_marker_publisher", name="campus_marker_publisher",
             parameters=[sim, {"layout_file": str(share / "maps" / "provisional_campus_layout.geojson"),
                               "waypoints_file": str(cfg_dir / "campus_waypoints.yaml")}], output="log"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             parameters=[str(cfg_dir / "ekf.yaml")], remappings=[("odometry/filtered", "/odometry/filtered")],
             output="log"),
    ]

    nav_yaml = str(cfg_dir / "nav2_params.yaml")
    if nav:
        map_yaml = str(share / "maps" / "provisional_map" / "campus_map.yaml")
        mask_yaml = str(share / "maps" / "provisional_map" / "keepout_mask.yaml")
        bt_xml = str(share / "behavior_trees" / "ackermann_navigate.xml")
        loc = [
            Node(package="nav2_map_server", executable="map_server", name="map_server", output="log",
                 parameters=[nav_yaml, {"yaml_filename": map_yaml}]),
            Node(package="nav2_map_server", executable="map_server", name="filter_mask_server", output="log",
                 parameters=[nav_yaml, {"yaml_filename": mask_yaml}]),
            Node(package="nav2_map_server", executable="costmap_filter_info_server", name="costmap_filter_info_server",
                 output="log", parameters=[nav_yaml]),
            Node(package="nav2_map_server", executable="costmap_filter_info_server", name="behavior_filter_info_server",
                 output="log", parameters=[nav_yaml]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_behavior",
                 output="log", parameters=[nav_yaml]),
            Node(package="nav2_amcl", executable="amcl", name="amcl", output="log",
                 parameters=[nav_yaml, {"initial_pose.x": sx, "initial_pose.y": sy, "initial_pose.yaw": syaw}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
                 output="log", parameters=[nav_yaml]),
        ]
        navn = [
            Node(package="nav2_planner", executable="planner_server", name="planner_server", output="log",
                 parameters=[nav_yaml]),
            Node(package="nav2_controller", executable="controller_server", name="controller_server", output="log",
                 parameters=[nav_yaml, {"FollowPath.desired_linear_vel": max_speed}],
                 remappings=[("cmd_vel", "/nav/cmd_vel")]),
            Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="log",
                 parameters=[nav_yaml], remappings=[("cmd_vel", "/nav/cmd_vel")]),
            Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="log",
                 parameters=[nav_yaml, {"default_nav_to_pose_bt_xml": bt_xml}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
                 output="log", parameters=[nav_yaml]),
        ]
        # Lifecycle managers start 4 s after the nodes they manage: under load their get_state service was
        # sometimes not discovered yet and the manager aborted the whole bring-up (AMCL / Nav2 never active).
        is_manager = lambda n: getattr(n, "node_executable", "") == "lifecycle_manager"  # noqa: E731
        actions.append(TimerAction(period=8.0, actions=[n for n in loc if not is_manager(n)]))
        actions.append(TimerAction(period=12.0, actions=[n for n in loc if is_manager(n)]))
        actions.append(TimerAction(period=12.0, actions=[n for n in navn if not is_manager(n)]))
        actions.append(TimerAction(period=16.0, actions=[n for n in navn if is_manager(n)]))
    if behavior:
        sensors = yaml.safe_load(sensor_cfg.read_text())
        lm = sensors["lidar"]["mount"]
        fx = float(vehicle["body_length"]) - float(vehicle["rear_overhang"])
        actions.append(TimerAction(period=10.0, actions=[
            Node(package="adas_perception_bridge", executable="obstacle_tracker", name="obstacle_tracker",
                 output="screen", parameters=[str(cfg_dir / "obstacle_tracker.yaml"), {
                     "static_map_yaml": str(share / "maps" / "provisional_map" / "campus_map.yaml"),
                     "sensor_config_file": str(sensor_cfg), "front_x": fx,
                     "calibration_file": str(share / "calibration" / "sim_camera_ground_homography.yaml"),
                     "semantic_label_names": list(sensors["semantic_camera"]["label_names"])}]),
            Node(package="adas_campus_navigation", executable="route_manager", name="route_manager", output="log",
                 parameters=[sim, {"drivable_geometry_file": str(cfg_dir / "drivable_geometry.yaml")}]),
            Node(package="adas_behavior_planner", executable="behavior_planner", name="behavior_planner",
                 output="screen", parameters=[str(cfg_dir / "behavior_planner.yaml"), {
                     "max_speed": max_speed,
                     "keepout_mask_yaml": str(share / "maps" / "provisional_map" / "keepout_mask.yaml"),
                     "drivable_geometry_file": str(cfg_dir / "drivable_geometry.yaml"),
                     "lidar_mount": [float(lm[0]), float(lm[1])],
                     "footprint": [2.10, 0.40, float(vehicle["body_width"]) / 2.0 + 0.05, 0.05]}]),
        ]))
    if slam:
        actions.append(TimerAction(period=8.0, actions=[Node(
            package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="log",
            parameters=[str(cfg_dir / "slam_toolbox.yaml")])]))

    if perception:
        # cap PyTorch's CPU threads (inference bursts on all cores starved the sensor relays and the supervisor)
        pcfg = yaml.safe_load((cfg_dir / "perception.yaml").read_text())["yolo_detector"]["ros__parameters"]
        threads = int(pcfg.get("torch_threads", 0))
        env = {"OMP_NUM_THREADS": str(threads)} if threads > 0 else {}
        actions.append(TimerAction(period=6.0, actions=[Node(
            package="adas_perception_bridge", executable="yolo_detector", name="yolo_detector", output="screen",
            parameters=[str(cfg_dir / "perception.yaml"), {"model_path": model_path}], additional_env=env)]))
    if rviz:
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", str(share / "rviz" / "campus_sim.rviz")], parameters=[sim]))

    if scenario != "none":
        runner = Node(
            package="adas_campus_navigation", executable="scenario_runner", name="scenario_runner", output="screen",
            parameters=[sim, {
                "scenario": scenario, "scenarios_file": str(cfg_dir / "scenarios.yaml"),
                "waypoints_file": str(cfg_dir / "campus_waypoints.yaml"), "results_dir": results_dir,
                "world_name": WORLD_NAME, "models_dir": str(share / "models"), "max_speed": max_speed,
                "planner_min_turning_radius": float(vehicle["planner_min_turning_radius"]),
                "wheelbase": float(vehicle["wheelbase"]),
                "max_steering_angle_deg": float(vehicle["max_steering_angle_deg"]),
                "front_x": float(vehicle["body_length"]) - float(vehicle["rear_overhang"]),
                "rear_overhang": float(vehicle["rear_overhang"]),
                "half_width": float(vehicle["body_width"]) / 2.0,
                "keepout_mask_yaml": str(share / "maps" / "provisional_map" / "keepout_mask.yaml")}])
        actions.append(TimerAction(period=15.0, actions=[runner]))
        if _truthy(get("exit_after_scenario")):
            actions.append(RegisterEventHandler(OnProcessExit(target_action=runner, on_exit=[
                LogInfo(msg="[BRINGUP] scenario finished - shutting down"), EmitEvent(event=Shutdown())])))
    return actions


def _macos_library_path() -> list:
    """macOS: rebuild DYLD_LIBRARY_PATH from AMENT_PREFIX_PATH.

    System Integrity Protection strips DYLD_* variables whenever a protected binary such as
    /usr/bin/timeout, /usr/bin/env or /bin/sh is in the process chain. Packages with generated
    message libraries (adas_interfaces) are found by name at run time and need it.
    """
    import platform
    if platform.system() != "Darwin":
        return []
    libs = [str(Path(pfx) / "lib") for pfx in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
            if pfx and (Path(pfx) / "lib").is_dir()]
    current = [p for p in os.environ.get("DYLD_LIBRARY_PATH", "").split(os.pathsep) if p]
    merged = list(dict.fromkeys(libs + current))
    return [SetEnvironmentVariable("DYLD_LIBRARY_PATH", os.pathsep.join(merged))] if merged else []


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("adas_gazebo_bringup"))
    args = [
        DeclareLaunchArgument("scenario", default_value="none"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("nav", default_value="true"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("perception", default_value="true"),
        DeclareLaunchArgument("behavior", default_value="true"),
        DeclareLaunchArgument("model_path", default_value=""),
        DeclareLaunchArgument("start", default_value="A_BLOCK_GATE"),
        DeclareLaunchArgument("results_dir", default_value=""),
        DeclareLaunchArgument("max_speed", default_value=""),
        DeclareLaunchArgument("exit_after_scenario", default_value="false"),
    ]
    resource_paths = os.pathsep.join(filter(None, [str(share / "models"), os.environ.get("GZ_SIM_RESOURCE_PATH", "")]))
    env = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_paths),
        *_macos_library_path(),
        # Keep Gazebo transport discovery on the loopback interface (single-machine sim).
        SetEnvironmentVariable("GZ_IP", os.environ.get("GZ_IP", "127.0.0.1")),
    ]
    return LaunchDescription(args + env + [OpaqueFunction(function=_setup)])
