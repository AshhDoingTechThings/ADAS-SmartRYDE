"""Real-world perception validation tools for the ADAS-SmartRYDE campus YOLOv8 model.

Offline, read-only analysis: data inventory, duplicate/leakage audit, baseline inference,
ground-truth evaluation and report generation. Nothing here trains or replaces the
checkpoint, and nothing touches vehicle actuation (no ROS, no GPIO, no motion).
"""

__version__ = "0.1.0"
