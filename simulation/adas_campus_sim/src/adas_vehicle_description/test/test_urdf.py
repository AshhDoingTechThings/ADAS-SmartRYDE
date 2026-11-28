"""Checks that the xacro expands, parses and matches vehicle_dimensions.yaml."""
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[1]
XACRO = PKG / "urdf" / "adas_golf_cart.urdf.xacro"
VCFG = WS / "config" / "vehicle_dimensions.yaml"
SCFG = WS / "config" / "sensors.yaml"


def _urdf() -> ET.Element:
    out = subprocess.run(["xacro", str(XACRO), f"vehicle_config:={VCFG}", f"sensor_config:={SCFG}"],
                         check=True, capture_output=True, text=True).stdout
    return ET.fromstring(out)


def _joint(root: ET.Element, name: str) -> ET.Element:
    j = root.find(f"joint[@name='{name}']")
    assert j is not None, name
    return j


def test_expands_and_has_required_frames():
    root = _urdf()
    links = {l.get("name") for l in root.findall("link")}
    for frame in ["base_footprint", "base_link", "laser_frame", "camera_link", "camera_optical_frame", "imu_link",
                  "gps_link", "ultrasonic_front_left", "ultrasonic_front_center", "ultrasonic_front_right",
                  "ultrasonic_rear"]:
        assert frame in links, frame


def test_ackermann_geometry_matches_config():
    v = yaml.safe_load(VCFG.read_text())["vehicle"]
    root = _urdf()
    fl = [float(x) for x in _joint(root, "front_left_steer_joint").find("origin").get("xyz").split()]
    fr = [float(x) for x in _joint(root, "front_right_steer_joint").find("origin").get("xyz").split()]
    rl = [float(x) for x in _joint(root, "rear_left_wheel_joint").find("origin").get("xyz").split()]
    assert math.isclose(fl[0], v["wheelbase"]) and math.isclose(fr[0], v["wheelbase"])
    assert math.isclose(fl[1] - fr[1], v["track_front"])
    assert math.isclose(2 * rl[1], v["track_rear"]) and rl[0] == 0.0
    for name in ("front_left_steer_joint", "front_right_steer_joint"):
        j = _joint(root, name)
        assert j.get("type") == "revolute"
        assert j.find("axis").get("xyz") == "0 0 1"
        assert math.isclose(float(j.find("limit").get("upper")), math.radians(v["steering_joint_limit_deg"]))


def test_no_differential_drive_plugin():
    text = XACRO.read_text()
    assert "diff-drive" not in text and "DiffDrive" not in text
    assert text.count("JointPositionController") >= 2  # one per steering knuckle


def test_lidar_is_single_plane():
    root = _urdf()
    lidar = [s for s in root.iter("sensor") if s.get("name") == "rplidar_a1m8"][0]
    assert lidar.find("lidar/scan/vertical/samples").text.strip() == "1"
