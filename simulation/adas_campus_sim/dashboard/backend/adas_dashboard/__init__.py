"""ADAS-SmartRYDE Mission Control backend.

A local FastAPI + rclpy gateway between the ROS 2 / Gazebo simulation and the
browser dashboard. SIMULATION ONLY: it never publishes actuator commands; its
only write paths are the safety supervisor's Trigger services and Nav2's
NavigateToPose action (see config/dashboard_topics.yaml).
"""

__version__ = "0.1.0"

HARDWARE_OUTPUTS_ENABLED = False
SIMULATION_NOTICE = "SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED"
