"""YOLO perception bridge for the simulated camera.

Reuses the team's historic campus YOLOv8n checkpoint (train4, 21 classes).
Class names are read from the checkpoint at runtime (``model.names``) -
never hardcoded. Thresholds, device and model path are ROS parameters.

IMPORTANT - simulation-to-real domain gap: the checkpoint was trained on real
campus photographs; Gazebo renders flat-shaded boxes. Detections (or the lack
of them) here say NOTHING about real-world accuracy. Metric obstacle distance
is never inferred from 2D boxes; obstacle avoidance uses LiDAR/costmap
geometry.

Graceful degradation: if ultralytics/torch are missing or the weights cannot
be loaded, the node stays up and publishes ``UNAVAILABLE: <reason>`` on
/perception/status instead of crashing, so simulation + navigation still run.

Topics
  sub  /camera/image_raw            sensor_msgs/Image (rgb8 / bgr8)
  pub  /perception/detections       vision_msgs/Detection2DArray (header = image header)
  pub  /perception/image_annotated  sensor_msgs/Image (rgb8)
  pub  /perception/status           std_msgs/String JSON (transient-local)
  pub  /perception/road_mask        sensor_msgs/Image mono8 - ONLY if a *segmentation*
                                    checkpoint is supplied; otherwise never published.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, Optional

import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

ROAD_CLASSES_DEFAULT = ["ROADS", "ROAD-2", "CC-ROAD", "C-BLOCK-PATH"]


def image_to_numpy(msg: Image) -> np.ndarray:
    """Decode an rgb8/bgr8/rgba8/mono8 ROS image into an RGB uint8 array."""
    enc = msg.encoding.lower()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(f"unsupported encoding {msg.encoding!r}")
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    img = buf.reshape(msg.height, msg.step)[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    if enc == "bgr8":
        img = img[:, :, ::-1]
    elif enc in ("rgba8", "bgra8"):
        img = img[:, :, :3] if enc == "rgba8" else img[:, :, 2::-1]
    elif enc == "mono8":
        img = np.repeat(img, 3, axis=2)
    return np.ascontiguousarray(img)


def numpy_to_image(arr: np.ndarray, header, encoding: str = "rgb8") -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = arr.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    ch = 1 if arr.ndim == 2 else arr.shape[2]
    msg.step = msg.width * ch
    msg.data = np.ascontiguousarray(arr).tobytes()
    return msg


class YoloDetector(Node):
    def __init__(self) -> None:
        super().__init__("yolo_detector")
        p = self.declare_parameter
        self.model_path = str(p("model_path", "").value)
        self.conf = float(p("confidence_threshold", 0.40).value)
        self.iou = float(p("iou_threshold", 0.50).value)
        self.device = str(p("device", "cpu").value)
        self.max_rate = float(p("max_inference_rate_hz", 2.0).value)
        self.publish_annotated = bool(p("publish_annotated", True).value)
        self.road_classes = list(p("road_classes", ROAD_CLASSES_DEFAULT).value)
        # Cap PyTorch's CPU thread pool: inference bursts on every core starve the rest of the simulation
        # (sensor relays, supervisor) on a laptop. Does not change the detections.
        self.torch_threads = int(p("torch_threads", 2).value)
        self.model: Any = None
        self.names: dict[int, str] = {}
        self.task: Optional[str] = None
        self.available = False
        self.reason = ""
        self.frames = 0
        self.last_infer_wall = 0.0
        self.last_ms: Optional[float] = None
        self.last_counts: dict[str, int] = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "/perception/status", latched)
        self.det_pub = self.create_publisher(Detection2DArray, "/perception/detections", 10)
        self.ann_pub = self.create_publisher(Image, "/perception/image_annotated", 2)
        self.mask_pub = self.create_publisher(Image, "/perception/road_mask", 2)
        self._load()
        self.create_subscription(Image, "/camera/image_raw", self._on_image, qos_profile_sensor_data)
        self.create_timer(2.0, self._publish_status)
        self._publish_status()

    def _load(self) -> None:
        if not self.model_path:
            self.reason = "model_path parameter is empty"
        elif not Path(self.model_path).exists():
            self.reason = f"weights not found: {self.model_path}"
        else:
            try:
                from ultralytics import YOLO  # optional dependency, imported lazily
                if self.torch_threads > 0:
                    import torch
                    torch.set_num_threads(self.torch_threads)
                self.model = YOLO(self.model_path)
                self.names = {int(k): str(v) for k, v in dict(self.model.names).items()}
                self.task = getattr(self.model, "task", None)
                # Warm-up so the first real frame is not delayed by lazy init.
                self.model.predict(np.zeros((480, 640, 3), dtype=np.uint8), verbose=False, device=self.device)
                self.available = True
            except Exception as exc:  # broad on purpose: any failure -> degrade, don't crash
                self.reason = f"failed to load model: {exc!r}"
        if self.available:
            seg = "available" if self.task == "segment" else "UNAVAILABLE (checkpoint task is %r, not 'segment')" % self.task
            self.get_logger().info(
                f"[PERCEPTION] loaded {self.model_path} task={self.task} classes={len(self.names)} "
                f"device={self.device}; road segmentation {seg}. Simulation results do not reflect real-world accuracy.")
        else:
            self.get_logger().warn(f"[PERCEPTION] UNAVAILABLE: {self.reason}. Simulation/navigation continue without it.")

    def _publish_status(self) -> None:
        status = {
            "available": self.available,
            "reason": self.reason,
            "model_path": self.model_path,
            "task": self.task,
            "num_classes": len(self.names),
            "class_names": [self.names[k] for k in sorted(self.names)],
            "road_segmentation": self.available and self.task == "segment",
            "frames_processed": self.frames,
            "last_inference_ms": self.last_ms,
            "last_counts": self.last_counts,
            "note": "Gazebo renderings differ from the real training images (domain gap); "
                    "these detections are not a measure of real-world performance.",
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def _on_image(self, msg: Image) -> None:
        if not self.available:
            return
        now = time.monotonic()
        if self.max_rate > 0 and now - self.last_infer_wall < 1.0 / self.max_rate:
            return
        self.last_infer_wall = now
        try:
            img = image_to_numpy(msg)
        except ValueError as exc:
            self.get_logger().warn(f"[PERCEPTION] {exc}", throttle_duration_sec=10.0)
            return
        t0 = time.perf_counter()
        # ultralytics expects BGR numpy arrays
        res = self.model.predict(img[:, :, ::-1], conf=self.conf, iou=self.iou, verbose=False, device=self.device)[0]
        self.last_ms = round((time.perf_counter() - t0) * 1000.0, 1)
        self.frames += 1
        out = Detection2DArray()
        out.header = msg.header
        counts: dict[str, int] = {}
        boxes = res.boxes
        if boxes is not None and len(boxes):
            xyxy = boxes.xyxy.cpu().numpy()
            confs = boxes.conf.cpu().numpy()
            clss = boxes.cls.cpu().numpy().astype(int)
            for (x1, y1, x2, y2), c, k in zip(xyxy, confs, clss):
                name = self.names.get(int(k), str(k))
                counts[name] = counts.get(name, 0) + 1
                d = Detection2D()
                d.header = msg.header
                d.bbox.center.position.x = float((x1 + x2) / 2.0)
                d.bbox.center.position.y = float((y1 + y2) / 2.0)
                d.bbox.size_x = float(x2 - x1)
                d.bbox.size_y = float(y2 - y1)
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = name
                hyp.hypothesis.score = float(c)
                d.results.append(hyp)
                d.id = name
                out.detections.append(d)
        self.last_counts = counts
        self.det_pub.publish(out)
        if self.publish_annotated:
            ann = res.plot()[:, :, ::-1]  # plot() returns BGR
            self.ann_pub.publish(numpy_to_image(ann, msg.header, "rgb8"))
        if self.task == "segment" and res.masks is not None:
            mask = np.zeros(img.shape[:2], dtype=np.uint8)
            for m, k in zip(res.masks.data.cpu().numpy(), boxes.cls.cpu().numpy().astype(int)):
                if self.names.get(int(k)) in self.road_classes:
                    mask |= (m > 0.5).astype(np.uint8) * 255
            self.mask_pub.publish(numpy_to_image(mask, msg.header, "mono8"))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
