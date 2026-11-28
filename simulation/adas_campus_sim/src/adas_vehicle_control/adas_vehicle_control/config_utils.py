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


def effective_max_speed(vehicle: dict[str, Any], override: float = 0.0) -> float:
    """Speed cap actually used by the drive chain [m/s].

    ``override`` <= 0 means "use vehicle_dimensions.yaml max_speed". A positive override
    (the launch argument ``max_speed:=``) replaces it but can never exceed ``hard_max_speed``.
    """
    hard = float(vehicle["hard_max_speed"])
    if override < 0 or not math.isfinite(override):
        raise ValueError(f"max_speed override must be a finite value >= 0, got {override!r}")
    if override > hard:
        raise ValueError(f"max_speed override {override} m/s exceeds hard_max_speed {hard} m/s")
    return min(float(override) if override > 0 else float(vehicle["max_speed"]), hard)
