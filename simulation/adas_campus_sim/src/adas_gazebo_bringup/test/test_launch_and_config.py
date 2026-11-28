"""Static checks for launch files and Nav2/robot_localization configs."""
import ast
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[1]
CFG = WS / "config"


def test_launch_files_parse():
    for f in (PKG / "launch").glob("*.launch.py"):
        ast.parse(f.read_text(), filename=str(f))


def test_launch_has_no_hardware_imports():
    for f in (PKG / "launch").glob("*.launch.py"):
        text = f.read_text()
        for bad in ("RPi", "gpiozero", "serial.Serial", "smbus", "Jetson.GPIO", "can."):
            assert bad not in text, f"{bad} referenced in {f.name}"


def test_planner_is_ackermann_aware():
    nav = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    v = yaml.safe_load((CFG / "vehicle_dimensions.yaml").read_text())["vehicle"]
    gp = nav["planner_server"]["ros__parameters"]["GridBased"]
    assert gp["plugin"] == "nav2_smac_planner::SmacPlannerHybrid"
    assert gp["motion_model_for_search"] in ("DUBIN", "REEDS_SHEPP")
    assert math.isclose(gp["minimum_turning_radius"], v["planner_min_turning_radius"])
    physical = v["wheelbase"] / math.tan(math.radians(v["max_steering_angle_deg"]))
    assert gp["minimum_turning_radius"] >= physical, "planner radius must not be tighter than the vehicle can turn"


def test_controller_never_rotates_in_place():
    nav = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    fp = nav["controller_server"]["ros__parameters"]["FollowPath"]
    assert fp["use_rotate_to_heading"] is False
    assert fp["allow_reversing"] is False
    assert fp["desired_linear_vel"] <= yaml.safe_load((CFG / "vehicle_dimensions.yaml").read_text())["vehicle"]["max_speed"] + 1e-9


def test_behavior_tree_has_no_spin_or_backup():
    root = ET.parse(PKG / "behavior_trees" / "ackermann_navigate.xml").getroot()
    tags = {e.tag for e in root.iter()}
    assert "Spin" not in tags and "BackUp" not in tags
    assert "ComputePathToPose" in tags and "FollowPath" in tags


def test_footprint_matches_vehicle():
    nav = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    v = yaml.safe_load((CFG / "vehicle_dimensions.yaml").read_text())["vehicle"]
    fp = yaml.safe_load(nav["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"])
    xs = [p[0] for p in fp]
    ys = [p[1] for p in fp]
    pad = v["footprint_padding"]
    assert math.isclose(max(xs), v["body_length"] - v["rear_overhang"] + pad, abs_tol=1e-6)
    assert math.isclose(min(xs), -v["rear_overhang"] - pad, abs_tol=1e-6)
    assert math.isclose(max(ys), v["body_width"] / 2 + pad, abs_tol=1e-6)


def test_ekf_does_not_fuse_placeholder_gnss():
    ekf = yaml.safe_load((CFG / "ekf.yaml").read_text())["ekf_filter_node"]["ros__parameters"]
    assert not any(k.startswith("navsat") or "gps" in str(v) for k, v in ekf.items() if k.endswith("0"))
    assert ekf["two_d_mode"] is True and ekf["base_link_frame"] == "base_footprint"


def test_keepout_filter_topics_are_absolute():
    """Regression: relative names resolved inside each costmap namespace, so the mask was never applied."""
    nav = yaml.safe_load((CFG / "nav2_params.yaml").read_text())
    info = nav["costmap_filter_info_server"]["ros__parameters"]
    assert info["filter_info_topic"].startswith("/") and info["mask_topic"].startswith("/")
    assert nav["filter_mask_server"]["ros__parameters"]["topic_name"] == info["mask_topic"]
    kf = nav["global_costmap"]["global_costmap"]["ros__parameters"]["keepout_filter"]
    assert kf["filter_info_topic"] == info["filter_info_topic"]
    assert "keepout_filter" in nav["global_costmap"]["global_costmap"]["ros__parameters"]["filters"]


def test_max_speed_reaches_the_whole_drive_chain():
    """max_speed:= must set Nav2's target speed, the adapter, the vehicle interface and the supervisor."""
    text = (PKG / "launch" / "campus_sim.launch.py").read_text()
    assert '"FollowPath.desired_linear_vel": max_speed' in text
    assert text.count('"vehicle_config_file": str(vehicle_cfg), "max_speed": max_speed') == 2   # interface + adapter
    assert '"max_speed": max_speed,\n                          "camera_required": True' in text   # supervisor
    assert "must be > 0 and <= hard_max_speed" in text
