"""Static guards: the dashboard has no actuator path and no shell execution.

The dashboard may only (a) subscribe, (b) call the supervisor's Trigger services
listed in dashboard_topics.yaml and (c) send NavigateToPose goals. It must never
publish velocity / Ackermann / joint / throttle / brake / steering commands and
never import hardware libraries.
"""
from __future__ import annotations

import ast
import re
from pathlib import Path

from conftest import WORKSPACE

import adas_dashboard
from adas_dashboard.config.interfaces import load_interface_config

PKG = Path(adas_dashboard.__file__).parent
SOURCES = sorted(PKG.rglob("*.py"))
HARDWARE_MODULES = {"RPi", "gpiozero", "serial", "smbus", "smbus2", "Jetson", "can", "pigpio", "spidev",
                    "periphery", "board", "busio", "adafruit_servokit"}
ACTUATOR_PATTERN = re.compile(r"cmd_vel|ackermann_cmd|cmd_pos|throttle_cmd|brake_cmd|steer.*cmd|/joint_command",
                              re.I)


def _tree(path: Path) -> ast.Module:
    return ast.parse(path.read_text(), filename=str(path))


def test_hardware_outputs_flag_false():
    assert adas_dashboard.HARDWARE_OUTPUTS_ENABLED is False


def test_no_publishers_created():
    for src in SOURCES:
        for node in ast.walk(_tree(src)):
            if isinstance(node, ast.Attribute) and node.attr in ("create_publisher", "publish"):
                raise AssertionError(f"{src.name}: uses .{node.attr} - the dashboard must not publish")


def test_no_hardware_or_actuator_message_imports():
    for src in SOURCES:
        for node in ast.walk(_tree(src)):
            mods: list[str] = []
            if isinstance(node, ast.Import):
                mods = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                mods = [node.module]
            for m in mods:
                assert m.split(".")[0] not in HARDWARE_MODULES, f"{src.name} imports {m}"
                assert not m.startswith("ackermann_msgs"), f"{src.name} imports {m}"


def test_no_shell_execution():
    for src in SOURCES:
        text = src.read_text()
        assert "shell=True" not in text, src.name
        assert "os.system" not in text and "os.popen" not in text, src.name
        for node in ast.walk(_tree(src)):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in ("eval", "exec"):
                raise AssertionError(f"{src.name}: {node.func.id}()")


def test_interface_map_has_no_command_topics():
    cfg = load_interface_config(WORKSPACE / "config" / "dashboard_topics.yaml")
    for name, s in cfg.streams.items():
        assert not ACTUATOR_PATTERN.search(s.topic), f"stream {name} subscribes to a command topic {s.topic}"
    assert {s.name for s in cfg.services.values()} == {"/safety/arm_autonomous", "/safety/disarm",
                                                       "/safety/estop", "/safety/reset"}
    assert all(s.type_name == "std_srvs/srv/Trigger" for s in cfg.services.values())
    assert [a.name for a in cfg.actions.values()] == ["/navigate_to_pose"]


def test_api_has_no_actuator_routes(client):
    paths = set(client.get("/openapi.json").json()["paths"])
    for p in paths:
        assert not ACTUATOR_PATTERN.search(p), p
        assert not any(w in p for w in ("velocity", "throttle", "brake", "steer", "gpio", "teleop", "manual"))
