"""Workspace-level guard tests (run with: python -m pytest tests).

These enforce the project's hard rules: no physical hardware access from the
simulation packages, provisional map labelling, and no invented coordinates.
"""
import ast
import json
import re
from pathlib import Path

import yaml

WS = Path(__file__).resolve().parents[1]
SRC = WS / "src"
HARDWARE_MODULES = {"RPi", "RPi.GPIO", "gpiozero", "serial", "smbus", "smbus2", "Jetson", "Jetson.GPIO", "can",
                    "pigpio", "spidev", "periphery", "board", "busio", "adafruit_servokit"}


def _imports(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(), filename=str(path))
    mods = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module:
            mods.add(node.module)
    return mods


def test_no_hardware_libraries_imported_anywhere():
    offenders = {}
    for py in list(SRC.rglob("*.py")) + list((WS / "scripts").glob("*.py")):
        bad = {m for m in _imports(py) if m in HARDWARE_MODULES or m.split(".")[0] in {"RPi", "gpiozero", "Jetson"}}
        if bad:
            offenders[str(py.relative_to(WS))] = sorted(bad)
    assert not offenders, f"hardware libraries imported in simulation code: {offenders}"


def test_hardware_output_flag_is_false():
    text = (SRC / "adas_vehicle_control" / "adas_vehicle_control" / "config_utils.py").read_text()
    assert re.search(r"^HARDWARE_OUTPUT_ENABLED\s*=\s*False\s*$", text, re.M)


def test_world_and_layout_are_labelled_provisional():
    world = (WS / "worlds" / "vjit_campus_provisional.sdf").read_text()
    assert "PROVISIONAL" in world and "NOT AN ACCURATE VJIT MAP" in world
    layout = json.loads((WS / "maps" / "provisional_campus_layout.geojson").read_text())
    assert layout["properties"]["verified"] is False and layout["properties"]["datum"] is None


def test_no_invented_gps_datum_in_world():
    world = (WS / "worlds" / "vjit_campus_provisional.sdf").read_text()
    lat = float(re.search(r"<latitude_deg>([-\d.]+)</latitude_deg>", world).group(1))
    lon = float(re.search(r"<longitude_deg>([-\d.]+)</longitude_deg>", world).group(1))
    assert (lat, lon) == (0.0, 0.0), "provisional world must use the explicit 0/0 placeholder datum"


def test_vehicle_config_marked_provisional_and_speed_walking_pace():
    v = yaml.safe_load((WS / "config" / "vehicle_dimensions.yaml").read_text())["vehicle"]
    assert v["provisional"] is True
    assert v["max_speed"] <= 0.5 + 1e-9 and v["allow_reverse"] is False
    s = yaml.safe_load((WS / "config" / "safety_supervisor.yaml").read_text())["safety_supervisor"]["ros__parameters"]
    assert s["max_speed"] <= 0.5 + 1e-9


def test_lidar_is_2d():
    s = yaml.safe_load((WS / "config" / "sensors.yaml").read_text())
    assert "3d" not in json.dumps(s["lidar"]).lower() or "never as 3d" in json.dumps(s["lidar"]).lower()
    xacro = (SRC / "adas_vehicle_description" / "urdf" / "adas_golf_cart.urdf.xacro").read_text()
    lidar_block = xacro[xacro.index('name="rplidar_a1m8"'):xacro.index("</sensor>", xacro.index('name="rplidar_a1m8"'))]
    assert "<vertical><samples>1</samples>" in lidar_block


def test_historic_project_not_referenced_for_writing():
    """Nothing in the simulation writes into the original (read-only) project path."""
    for py in list(SRC.rglob("*.py")) + list((WS / "scripts").glob("*.py")):
        assert "Windows.old" not in py.read_text(), py
