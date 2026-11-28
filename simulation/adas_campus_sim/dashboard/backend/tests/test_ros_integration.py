"""Tests that need rclpy and the ROS 2 message packages (run in the ROS CI job / after env.sh).

No simulator is needed: they start the real RosGateway, check the node's
interfaces against the config and convert real message types. They run on a
private ROS_DOMAIN_ID so they can never reach a simulator that happens to be running.
"""
from __future__ import annotations

import asyncio
import math
import time

import numpy as np
import pytest
from conftest import WORKSPACE

rclpy = pytest.importorskip("rclpy")
pytestmark = pytest.mark.ros

from sensor_msgs.msg import Image, LaserScan, Range  # noqa: E402
from vision_msgs.msg import Detection2DArray  # noqa: E402

from adas_dashboard import ros_converters as conv  # noqa: E402
from adas_dashboard.config.interfaces import load_interface_config  # noqa: E402
from adas_dashboard.ros_executor import RosGateway  # noqa: E402
from adas_dashboard.services.telemetry_builder import stream_defs  # noqa: E402
from adas_dashboard.state_store import StateStore  # noqa: E402

CFG = load_interface_config(WORKSPACE / "config" / "dashboard_topics.yaml")


@pytest.fixture(autouse=True)
def isolated_domain(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "87")


@pytest.fixture
def gateway():
    store = StateStore(stream_defs(CFG))
    gw = RosGateway(CFG, store)
    gw.start()
    yield gw, store
    gw.stop()


def test_gateway_starts_and_subscribes_exactly_the_configured_topics(gateway):
    gw, store = gateway
    assert gw.available, gw.detail
    node = gw._node
    subscribed = {s.topic_name for s in node.subscriptions}
    assert {s.topic for s in CFG.streams.values()} <= subscribed
    assert subscribed - {s.topic for s in CFG.streams.values()} <= {"/tf", "/tf_static", "/parameter_events"}
    # only rclpy's built-in /rosout and /parameter_events publishers
    assert {p.topic_name for p in node.publishers} <= {"/rosout", "/parameter_events"}
    assert {c.srv_name for c in node.trigger_clients.values()} == {s.name for s in CFG.services.values()}
    for _ in range(30):
        if store.value("ros_graph") is not None:
            break
        time.sleep(0.1)
    assert store.value("ros_graph") is not None


def test_commands_fail_cleanly_without_simulator(gateway):
    gw, _ = gateway
    out = asyncio.run(gw.call_trigger("estop", timeout_s=1.0))
    assert out.called is False and "not available" in out.message
    goal = asyncio.run(gw.send_goal(0.0, 0.0, 0.0, "map"))
    assert goal.accepted is False


def test_gateway_stops_cleanly():
    gw = RosGateway(CFG, StateStore(stream_defs(CFG)))
    gw.start()
    assert gw.available
    gw.stop()
    assert not gw.available


def test_real_laserscan_conversion():
    msg = LaserScan()
    msg.header.frame_id = "laser_frame"
    msg.angle_min, msg.angle_max, msg.angle_increment = -0.1, 0.1, 0.1
    msg.range_min, msg.range_max = 0.15, 12.0
    msg.ranges = [1.0, math.inf, 2.0]
    d = conv.scan_points(msg, 480)
    assert d["n_valid"] == 2 and np.allclose(d["points"][1], [2 * math.cos(0.1), 2 * math.sin(0.1)])


def test_real_image_and_range_and_detections():
    img = Image(height=2, width=2, encoding="bgr8", step=6, data=bytes([0, 0, 255] * 4))
    assert conv.image_to_rgb(img)[0, 0].tolist() == [255, 0, 0]
    r = Range(range=math.inf, min_range=0.03, max_range=4.5)
    assert conv.range_reading(r)["no_echo"] is True
    assert conv.detections(Detection2DArray()) == []
