"""Load vehicle / sensor YAML (single source of truth in config/)."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import yaml

# Hard rule for this package: simulation only. There is deliberately no code
# path that can drive GPIO, PWM, serial or CAN hardware.
HARDWARE_OUTPUT_ENABLED = False


def load_vehicle(path: str) -> dict[str, Any]:
    if not path or not Path(path).exists():
        raise FileNotFoundError(f"vehicle config not found: {path!r}")
    v = yaml.safe_load(Path(path).read_text())["vehicle"]
    v["max_steering_angle"] = math.radians(float(v["max_steering_angle_deg"]))
    v["max_steering_rate"] = math.radians(float(v["max_steering_rate_deg_s"]))
    return v
