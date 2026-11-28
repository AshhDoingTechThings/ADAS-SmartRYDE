#!/usr/bin/env python3
"""Save the latest simulated camera frame and YOLO-annotated frame as PNGs.

  python scripts/save_topic_images.py [--out screenshots] [--prefix name]
Images are simulated renderings (not real camera data).
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def to_bgr(msg: Image) -> np.ndarray:
    ch = 3
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * ch]
    arr = arr.reshape(msg.height, msg.width, ch)
    return arr[:, :, ::-1] if msg.encoding == "rgb8" else arr


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "screenshots")
    ap.add_argument("--prefix", default="sim")
    ap.add_argument("--timeout", type=float, default=15.0)
    a = ap.parse_args()
    rclpy.init()
    n = Node("save_topic_images")
    got: dict = {}
    n.create_subscription(Image, "/camera/image_raw", lambda m: got.__setitem__("camera", m), qos_profile_sensor_data)
    n.create_subscription(Image, "/perception/image_annotated", lambda m: got.__setitem__("yolo", m), 2)
    n.create_subscription(String, "/perception/status", lambda m: got.__setitem__("status", m.data),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    t0 = time.time()
    while time.time() - t0 < a.timeout and not ("camera" in got and "yolo" in got):
        rclpy.spin_once(n, timeout_sec=0.1)
    a.out.mkdir(parents=True, exist_ok=True)
    for k in ("camera", "yolo"):
        if k in got:
            p = a.out / f"{a.prefix}_{k}.png"
            img = np.ascontiguousarray(to_bgr(got[k]))
            cv2.putText(img, "SIMULATED (Gazebo) - PROVISIONAL campus", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 255), 1, cv2.LINE_AA)
            cv2.imwrite(str(p), img)
            print(p)
        else:
            print(f"no {k} image received")
    if "status" in got:
        s = json.loads(got["status"])
        print("perception:", {k: s.get(k) for k in ("available", "task", "num_classes", "frames_processed",
                                                    "last_counts", "last_inference_ms")})
    rclpy.shutdown()


if __name__ == "__main__":
    main()
