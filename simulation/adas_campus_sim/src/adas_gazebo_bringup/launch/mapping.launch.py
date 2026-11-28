"""SLAM mapping workflow (experimentation): Gazebo + sensors + safety + slam_toolbox + RViz.

    ros2 launch adas_gazebo_bringup mapping.launch.py
    # second terminal:
    ros2 run adas_vehicle_control keyboard_teleop
    ros2 service call /safety/arm_manual std_srvs/srv/Trigger
    # drive around, then save:
    ros2 run nav2_map_server map_saver_cli -f maps/slam_map --ros-args -p use_sim_time:=true

Nav2/AMCL are not started; the safety supervisor still enforces stop zones and
sensor timeouts in MANUAL_SIM. Simulation only.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("adas_gazebo_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("start", default_value="A_BLOCK_GATE"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / "campus_sim.launch.py")),
            launch_arguments={"slam": "true", "nav": "false", "perception": "false", "scenario": "none",
                              "gui": LaunchConfiguration("gui"), "rviz": LaunchConfiguration("rviz"),
                              "start": LaunchConfiguration("start")}.items()),
    ])
