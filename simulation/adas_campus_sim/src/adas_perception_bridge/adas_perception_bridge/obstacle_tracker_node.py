"""ROS 2 node: dynamic obstacle tracker (LiDAR geometry + camera semantics).

Subscriptions
  /scan                              sensor_msgs/LaserScan        (geometry, every scan)
  /perception/detections             vision_msgs/Detection2DArray (YOLOv8 train4; class_id = class name)
  /perception/semantic_detections    vision_msgs/Detection2DArray (SIMULATION ONLY: Gazebo bounding-box
                                     camera; class_id = integer label mapped by ``semantic_label_names``)
  TF map -> base_footprint           (AMCL + EKF)
Publications
  /perception/tracked_obstacles      adas_interfaces/TrackedObstacleArray (frame map, stamp = scan stamp)
  /perception/tracker_markers        visualization_msgs/MarkerArray

The node never publishes commands. Missing inputs are reported in the health fields of the array
(lidar_ok, camera_ok, localization_ok, calibration_valid) so that the behaviour planner can refuse
manoeuvres; they never make obstacles disappear.

The simulated semantic camera stands in for a perfectly trained detector because the campus YOLO
model cannot classify Gazebo primitives (domain gap). It is never available on real hardware and
is labelled CAMERA_SIM_SEMANTIC in every output.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import rclpy.executors
import yaml
from adas_interfaces.msg import TrackedObstacle, TrackedObstacleArray
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, Point32
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from .obstacle_tracking import (DEFAULT_CLASS_MAP, PERSON, STATIC, VEHICLE, CameraObservation, ObstacleTracker,
                                StaticMapFilter, TrackerConfig, base_to_map, load_calibration, scan_to_base)

CLASS_COLOURS = {PERSON: (1.0, 0.3, 0.1), VEHICLE: (0.2, 0.5, 1.0), STATIC: (0.6, 0.6, 0.6), "UNKNOWN": (1.0, 0.9, 0.0)}


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp(t: float) -> TimeMsg:
    sec = int(math.floor(t))
    return TimeMsg(sec=sec, nanosec=int((t - sec) * 1e9))


class ObstacleTrackerNode(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_tracker")
        p = self.declare_parameter
        cfg = TrackerConfig()
        for name in cfg.__dataclass_fields__:
            val = getattr(cfg, name)
            setattr(cfg, name, type(val)(p(name, val).value))
        self.map_frame = str(p("map_frame", "map").value)
        self.base_frame = str(p("base_frame", "base_footprint").value)
        self.front_x = float(p("front_x", 2.05).value)
        self.scan_timeout = float(p("scan_timeout", 0.6).value)
        self.camera_timeout = float(p("camera_timeout", 1.5).value)
        self.tf_timeout = float(p("localization_timeout", 0.5).value)
        self.image_height = int(p("image_height", 480).value)
        self.image_width = int(p("image_width", 640).value)
        map_yaml = str(p("static_map_yaml", "").value)
        sensor_file = str(p("sensor_config_file", "").value)
        calib_file = str(p("calibration_file", "").value)
        accepted = list(p("accepted_calibration_status", ["MEASURED"]).value)
        self.semantic_names = list(p("semantic_label_names",
                                     ["", "OBSTACLE-PERSON", "OBSTACLE-VEHICLE", "BARRIERS"]).value)
        self.use_semantic = bool(p("use_sim_semantic_camera", False).value)

        static = None
        if map_yaml and Path(map_yaml).exists():
            static = StaticMapFilter.from_map_yaml(map_yaml, cfg.static_margin)
        else:
            self.get_logger().warn(f"static map {map_yaml!r} not found: every return is a candidate obstacle")
        self.tracker = ObstacleTracker(cfg, static, DEFAULT_CLASS_MAP)
        self.calib = load_calibration(calib_file, accepted, (self.image_width, self.image_height))
        self.mount = (2.10, 0.0, 0.0)
        if sensor_file and Path(sensor_file).exists():
            m = yaml.safe_load(Path(sensor_file).read_text())["lidar"]["mount"]
            self.mount = (float(m[0]), float(m[1]), float(m[5]))

        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf, self)
        self.ego: Optional[tuple[float, float, float]] = None
        self.ego_stamp: Optional[float] = None
        self.scan_stamp: Optional[float] = None
        self.camera_stamps: dict[str, float] = {}
        self.assoc_stats = {"associated": 0, "camera_only": 0, "ignored": 0, "rej_behind": 0, "rej_u": 0, "rej_row": 0}
        self.camera_msgs: dict[str, int] = {}
        self.camera_boxes: dict[str, int] = {}
        self.create_timer(2.0, self._log_stats)

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, "/perception/detections",
                                 lambda m: self._on_detections(m, "CAMERA_YOLO"), 10)
        if self.use_semantic:
            self.create_subscription(Detection2DArray, "/perception/semantic_detections",
                                     lambda m: self._on_detections(m, "CAMERA_SIM_SEMANTIC"), 10)
        self.pub = self.create_publisher(TrackedObstacleArray, "/perception/tracked_obstacles", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/perception/tracker_markers", 10)
        self.get_logger().info(
            f"[TRACKER] up. calibration: {'VALID' if self.calib.valid else 'NOT USED'} ({self.calib.status}: "
            f"{self.calib.reason}); semantic camera (simulation only): {self.use_semantic}; "
            f"static map filter: {static is not None}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup(self, stamp: Time) -> Optional[tuple[float, float, float]]:
        for t in (stamp, Time()):
            try:
                tr = self.tf.lookup_transform(self.map_frame, self.base_frame, t)
            except TransformException:
                continue
            ts = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            if self._now() - ts > max(self.tf_timeout, 1.0) and ts > 0:
                return None
            self.ego_stamp = self._now()
            return (tr.transform.translation.x, tr.transform.translation.y, _yaw(tr.transform.rotation))
        return None

    def _on_scan(self, msg: LaserScan) -> None:
        now = self._now()
        self.scan_stamp = now
        ego = self._lookup(Time.from_msg(msg.header.stamp))
        if ego is not None:
            self.ego = ego
            pts = scan_to_base(np.asarray(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_min,
                               msg.range_max, self.mount)
            sensor = base_to_map(np.array([[self.mount[0], self.mount[1]]]), ego)[0]
            self.tracker.update_scan(base_to_map(pts, ego), (float(sensor[0]), float(sensor[1])), now)
        self._publish(msg.header.stamp, now)

    def _log_stats(self) -> None:
        if self.ego is not None:
            now = self._now()
            desc = []
            for o in self.tracker.outputs(self.ego, self.front_x, now)[:6]:
                desc.append(f"#{o.id} {o.semantic_class} ({o.position[0]:.1f},{o.position[1]:.1f}) ext {o.extent:.1f} "
                            f"{o.motion} {o.speed:.2f}m/s{' CONFLICT' if o.sensor_conflict else ''}")
            self.get_logger().info(f"[TRACKER] ego ({self.ego[0]:.1f},{self.ego[1]:.1f}) tracks: " + "; ".join(desc))
        self.get_logger().info(
            f"[TRACKER] tracks={len(self.tracker.tracks)} camera msgs={self.camera_msgs} boxes={self.camera_boxes} "
            f"association={self.assoc_stats}", throttle_duration_sec=4.0)

    def _on_detections(self, msg: Detection2DArray, source: str) -> None:
        now = self._now()
        self.camera_stamps[source] = now
        self.camera_msgs[source] = self.camera_msgs.get(source, 0) + 1
        self.camera_boxes[source] = self.camera_boxes.get(source, 0) + len(msg.detections)
        if self.ego is None:
            return
        obs: list[CameraObservation] = []
        for d in msg.detections:
            if not d.results:
                continue
            raw = d.results[0].hypothesis.class_id
            name = raw
            if source == "CAMERA_SIM_SEMANTIC":
                try:
                    k = int(float(raw))
                    name = self.semantic_names[k] if 0 <= k < len(self.semantic_names) else ""
                except ValueError:
                    pass
            cls = DEFAULT_CLASS_MAP.get(name)
            if cls is None:
                continue
            score = float(d.results[0].hypothesis.score) if source == "CAMERA_YOLO" else 0.95
            cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
            obs.append(CameraObservation(source, cls, score, cx - d.bbox.size_x / 2, cy - d.bbox.size_y / 2,
                                         cx + d.bbox.size_x / 2, cy + d.bbox.size_y / 2, now))
        if obs:
            st = self.tracker.add_camera(obs, self.calib, self.ego, self.image_height, now, self.image_width)
            for k, v in st.items():
                self.assoc_stats[k] = self.assoc_stats.get(k, 0) + v

    def _publish(self, stamp, now: float) -> None:
        arr = TrackedObstacleArray()
        arr.header.stamp = stamp
        arr.header.frame_id = self.map_frame
        arr.lidar_ok = self.scan_stamp is not None and now - self.scan_stamp <= self.scan_timeout
        cam_ages = {k: now - v for k, v in self.camera_stamps.items()}
        arr.camera_sources = sorted(k for k, a in cam_ages.items() if a <= self.camera_timeout)
        arr.camera_ok = bool(arr.camera_sources)
        arr.camera_age = float(min(cam_ages.values())) if cam_ages else -1.0
        arr.scan_age = float(now - self.scan_stamp) if self.scan_stamp is not None else -1.0
        arr.localization_ok = self.ego_stamp is not None and now - self.ego_stamp <= self.tf_timeout
        arr.calibration_valid = self.calib.valid
        arr.calibration_status = f"{self.calib.status}: {self.calib.reason}"
        if self.ego is not None:
            for o in self.tracker.outputs(self.ego, self.front_x, now):
                m = TrackedObstacle()
                m.id = o.id
                m.semantic_class, m.class_source, m.class_confidence = o.semantic_class, o.class_source, o.class_confidence
                m.person_possible, m.camera_confirmed = o.person_possible, o.camera_confirmed
                m.sensor_conflict, m.conflict_reason = o.sensor_conflict, o.conflict_reason
                m.position = Point(x=o.position[0], y=o.position[1], z=0.0)
                m.velocity.x, m.velocity.y = o.velocity
                m.speed, m.radius = o.speed, o.radius
                m.hull = [Point32(x=x, y=y, z=0.0) for x, y in o.hull]
                m.distance, m.bearing = o.distance, o.bearing
                m.position_std, m.velocity_std = o.position_std, o.velocity_std
                m.motion, m.stationary_time = o.motion, o.stationary_time
                m.detection_confidence, m.tracking_confidence = o.detection_confidence, o.tracking_confidence
                m.observations, m.age = o.observations, o.age
                m.last_observed = _stamp(o.last_observed)
                m.prediction_dt = o.prediction_dt
                m.predicted_positions = [Point(x=x, y=y, z=0.0) for x, y in o.predicted_positions]
                m.predicted_radii = list(o.predicted_radii)
                arr.obstacles.append(m)
        self.pub.publish(arr)
        self._markers(arr)

    def _markers(self, arr: TrackedObstacleArray) -> None:
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for o in arr.obstacles:
            r, g, b = CLASS_COLOURS.get(o.semantic_class, (1.0, 1.0, 1.0))
            cyl = Marker()
            cyl.header = arr.header
            cyl.ns, cyl.id, cyl.type, cyl.action = "tracks", int(o.id), Marker.CYLINDER, Marker.ADD
            cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z = o.position.x, o.position.y, 0.9
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = cyl.scale.y = max(2.0 * o.radius, 0.3)
            cyl.scale.z = 1.8
            cyl.color = ColorRGBA(r=r, g=g, b=b, a=0.6)
            ma.markers.append(cyl)
            txt = Marker()
            txt.header = arr.header
            txt.ns, txt.id, txt.type, txt.action = "track_labels", int(o.id), Marker.TEXT_VIEW_FACING, Marker.ADD
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = o.position.x, o.position.y, 2.2
            txt.scale.z = 0.4
            txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            txt.text = f"#{o.id} {o.semantic_class} {o.motion} {o.distance:.1f}m" + (" !" if o.sensor_conflict else "")
            ma.markers.append(txt)
            if o.predicted_positions:
                last = o.predicted_positions[-1]
                ring = Marker()
                ring.header = arr.header
                ring.ns, ring.id, ring.type, ring.action = "prediction", int(o.id), Marker.CYLINDER, Marker.ADD
                ring.pose.position.x, ring.pose.position.y, ring.pose.position.z = last.x, last.y, 0.02
                ring.pose.orientation.w = 1.0
                ring.scale.x = ring.scale.y = 2.0 * o.predicted_radii[-1]
                ring.scale.z = 0.02
                ring.color = ColorRGBA(r=r, g=g, b=b, a=0.2)
                ma.markers.append(ring)
        self.marker_pub.publish(ma)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
