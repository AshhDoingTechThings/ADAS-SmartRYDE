"""Message converters with stand-in objects (real-message variants live in test_ros_integration.py)."""
from __future__ import annotations

import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from adas_dashboard import ros_converters as conv
from adas_dashboard.services.image_codec import FrameTooLarge, encode_jpeg


def _stamp(t: float) -> NS:
    return NS(sec=int(t), nanosec=int((t % 1) * 1e9))


def _header(frame: str = "map", t: float = 12.5) -> NS:
    return NS(frame_id=frame, stamp=_stamp(t))


def _quat(yaw: float) -> NS:
    return NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def test_stamp_zero_is_unset():
    assert conv.stamp_to_float(_stamp(0)) is None
    assert conv.stamp_to_float(_stamp(12.25)) == 12.25


def test_odometry():
    msg = NS(header=_header("odom"), child_frame_id="base_footprint",
             pose=NS(pose=NS(position=NS(x=1.5, y=-2.0, z=0), orientation=_quat(0.5))),
             twist=NS(twist=NS(linear=NS(x=0.42), angular=NS(z=0.1))))
    d = conv.odometry(msg)
    assert d["x"] == 1.5 and d["v"] == 0.42 and abs(d["yaw"] - 0.5) < 1e-4 and d["frame"] == "odom"


def test_pose_covariance_std():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.09, 0.01
    msg = NS(header=_header(), pose=NS(pose=NS(position=NS(x=1, y=2), orientation=_quat(0)), covariance=cov))
    d = conv.pose_with_covariance(msg)
    assert d["std_xy"] == 0.3 and d["std_yaw"] == 0.1


def test_scan_filters_invalid_and_decimates():
    ranges = [math.inf, 0.05, 1.0, 2.0, float("nan"), 13.0] + [3.0] * 100
    msg = NS(header=_header("laser_frame"), ranges=ranges, angle_min=-1.0, angle_increment=0.01,
             range_min=0.15, range_max=12.0, angle_max=0.05)
    d = conv.scan_points(msg, max_points=10)
    assert d["n_beams"] == 106 and d["n_valid"] == 102
    assert d["points"].shape == (10, 2)
    assert d["min_range"] == 1.0
    assert np.all(np.isfinite(d["points"]))


def test_scan_with_no_returns():
    msg = NS(header=_header("laser_frame"), ranges=[math.inf] * 5, angle_min=0.0, angle_increment=0.1,
             range_min=0.15, range_max=12.0, angle_max=0.4)
    d = conv.scan_points(msg, 10)
    assert d["n_valid"] == 0 and d["min_range"] is None and d["points"].shape == (0, 2)


def test_transform_points():
    pts = np.array([[1.0, 0.0]])
    out = conv.transform_points_2d(pts, 10.0, 5.0, math.pi / 2)
    assert np.allclose(out, [[10.0, 6.0]])


@pytest.mark.parametrize("enc,channels", [("rgb8", 3), ("bgr8", 3), ("rgba8", 4), ("bgra8", 4), ("mono8", 1)])
def test_image_encodings(enc, channels):
    h, w = 4, 6
    raw = np.zeros((h, w, channels), dtype=np.uint8)
    raw[..., 0] = 200
    msg = NS(encoding=enc, height=h, width=w, step=w * channels, data=raw.tobytes())
    rgb = conv.image_to_rgb(msg)
    assert rgb.shape == (h, w, 3)
    if enc in ("bgr8", "bgra8"):
        assert rgb[0, 0, 2] == 200 and rgb[0, 0, 0] == 0
    elif enc in ("rgb8", "rgba8"):
        assert rgb[0, 0, 0] == 200


def test_image_rejects_unknown_encoding_and_short_buffer():
    with pytest.raises(ValueError):
        conv.image_to_rgb(NS(encoding="16UC1", height=1, width=1, step=2, data=b"\0\0"))
    with pytest.raises(ValueError):
        conv.image_to_rgb(NS(encoding="rgb8", height=10, width=10, step=30, data=b"\0" * 10))


def test_jpeg_is_downscaled_and_bounded():
    rgb = np.random.default_rng(0).integers(0, 255, (480, 1280, 3), dtype=np.uint8)
    data, w, h = encode_jpeg(rgb, max_width=640, quality=70, max_bytes=2_000_000)
    assert data[:2] == b"\xff\xd8" and (w, h) == (640, 240)
    with pytest.raises(FrameTooLarge):
        encode_jpeg(rgb, max_width=640, quality=95, max_bytes=20_000)


def test_detections_empty_and_best_hypothesis():
    assert conv.detections(NS(detections=[])) == []
    det = NS(results=[NS(hypothesis=NS(class_id="PERSON", score=0.4)), NS(hypothesis=NS(class_id="CAR", score=0.9))],
             bbox=NS(center=NS(position=NS(x=100.0, y=50.0)), size_x=20.0, size_y=40.0))
    out = conv.detections(NS(detections=[det]))
    assert out == [{"class_name": "CAR", "score": 0.9, "cx": 100.0, "cy": 50.0, "width": 20.0, "height": 40.0}]


def test_range_no_echo():
    msg = NS(header=_header("ultrasonic_rear"), range=math.inf, min_range=0.03, max_range=4.5)
    d = conv.range_reading(msg)
    assert d["range_m"] is None and d["no_echo"] is True
    d = conv.range_reading(NS(header=_header(), range=1.234, min_range=0.03, max_range=4.5))
    assert d["range_m"] == 1.234 and d["no_echo"] is False


def test_json_string_parse_error_is_flagged():
    assert conv.json_string(NS(data='{"state": "DISARMED"}')) == {"state": "DISARMED"}
    assert "_parse_error" in conv.json_string(NS(data="{oops"))
    assert "_parse_error" in conv.json_string(NS(data="[1,2]"))


def test_path_length_and_downsampling():
    poses = [NS(pose=NS(position=NS(x=float(i), y=0.0))) for i in range(101)]
    d = conv.path_points(NS(header=_header(), poses=poses), max_points=11)
    assert d["length_m"] == 100.0 and len(d["points"]) == 11 and d["points"][-1] == (100.0, 0.0)


def test_goal_status_latest():
    def st(uuid: int, status: int, t: float) -> NS:
        return NS(goal_info=NS(goal_id=NS(uuid=[uuid] * 16), stamp=_stamp(t)), status=status)
    d = conv.goal_status(NS(status_list=[st(2, 2, 20.0), st(1, 4, 10.0)]))
    assert d["latest"]["status"] == "executing" and d["latest"]["goal_id"] == "02" * 16
    assert conv.goal_status(NS(status_list=[]))["latest"] is None


def test_diagnostics_levels_bytes_and_int():
    msg = NS(status=[NS(name="a", level=b"\x00", message="ok", hardware_id="h"),
                     NS(name="b", level=2, message="bad", hardware_id="h")])
    out = conv.diagnostics(msg)
    assert [d["level"] for d in out] == ["OK", "ERROR"]


def test_gnss_placeholder_fields():
    msg = NS(header=_header("gps_link"), latitude=0.00001, longitude=-0.00002, altitude=1.0,
             status=NS(status=0), position_covariance=[2.25, 0, 0, 0, 2.25, 0, 0, 0, 9], position_covariance_type=2)
    d = conv.gnss(msg)
    assert d["status_text"] == "FIX" and d["horizontal_std_m"] == 1.5
