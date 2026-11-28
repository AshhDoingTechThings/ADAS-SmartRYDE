"""Tests for perception helpers (no ROS graph needed)."""
import math

import numpy as np
from sensor_msgs.msg import Image

from adas_perception_bridge.ultrasonic_range_converter_node import nearest_echo
from adas_perception_bridge.yolo_detector_node import image_to_numpy, numpy_to_image


def test_nearest_echo():
    assert nearest_echo([np.inf, 2.0, 1.5, 0.01], 0.03, 4.5) == 1.5
    assert math.isinf(nearest_echo([np.inf, np.inf], 0.03, 4.5))
    assert math.isinf(nearest_echo([5.0], 0.03, 4.5))


def test_image_roundtrip_rgb_and_bgr():
    arr = np.zeros((4, 6, 3), dtype=np.uint8)
    arr[..., 0] = 200
    msg = numpy_to_image(arr, Image().header, "rgb8")
    assert np.array_equal(image_to_numpy(msg), arr)
    msg.encoding = "bgr8"
    assert image_to_numpy(msg)[0, 0, 2] == 200


def test_image_with_row_padding():
    msg = Image()
    msg.height, msg.width, msg.encoding, msg.step = 2, 3, "rgb8", 12   # 3 padding bytes per row
    msg.data = bytes(range(24))
    out = image_to_numpy(msg)
    assert out.shape == (2, 3, 3) and out[1, 0, 0] == 12
