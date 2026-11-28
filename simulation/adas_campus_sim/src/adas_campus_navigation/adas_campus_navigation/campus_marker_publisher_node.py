"""Publish campus labels, outlines and waypoints as RViz markers (map frame).

Always includes the banner "PROVISIONAL — NOT AN ACCURATE VJIT MAP" when the
layout is not verified, so screenshots cannot be mistaken for a survey.
"""
from __future__ import annotations

import rclpy
import rclpy.executors
import yaml
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .campus_geometry import load_layout, rect_polygon


class CampusMarkerPublisher(Node):
    def __init__(self) -> None:
        super().__init__("campus_marker_publisher")
        layout_file = str(self.declare_parameter("layout_file", "").value)
        waypoints_file = str(self.declare_parameter("waypoints_file", "").value)
        self.layout = load_layout(layout_file)
        self.waypoints = {}
        if waypoints_file:
            with open(waypoints_file) as fh:
                self.waypoints = yaml.safe_load(fh).get("waypoints", {})
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/campus/markers", qos)
        self.markers = self._build()
        self.create_timer(5.0, lambda: self.pub.publish(self.markers))
        self.pub.publish(self.markers)

    def _marker(self, ns: str, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _build(self) -> MarkerArray:
        arr = MarkerArray()
        mid = 0
        xmin, ymin, xmax, ymax = self.layout.bounds()
        provisional = not self.layout.meta.get("verified", False)
        if provisional:
            banner = self._marker("banner", mid, Marker.TEXT_VIEW_FACING)
            mid += 1
            banner.pose.position.x = (xmin + xmax) / 2
            banner.pose.position.y = (ymin + ymax) / 2
            banner.pose.position.z = 25.0
            banner.scale.z = 6.0
            banner.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
            banner.text = "PROVISIONAL - NOT AN ACCURATE VJIT MAP"
            arr.markers.append(banner)
        colours = {"building": (0.9, 0.8, 0.5), "road": (0.5, 0.5, 0.55), "drivable_area": (0.5, 0.5, 0.55),
                   "footpath": (0.8, 0.75, 0.7), "landmark_area": (0.9, 0.5, 0.3), "wall": (0.6, 0.6, 0.6),
                   "parked_vehicle": (0.3, 0.5, 0.9), "tree": (0.2, 0.7, 0.2)}
        for f in self.layout.features:
            r, g, b = colours.get(f.kind, (1.0, 1.0, 1.0))
            if f.geometry_type == "Point":
                x, y = f.coords
                if f.kind != "parked_vehicle":
                    continue
                pts = rect_polygon(x, y, float(f.props.get("length", 4.2)), float(f.props.get("width", 1.8)),
                                   float(f.props.get("yaw", 0.0)))
                pts = pts + [pts[0]]
            else:
                pts = list(f.coords) + ([f.coords[0]] if f.geometry_type == "Polygon" else [])
            line = self._marker(f"outline_{f.kind}", mid, Marker.LINE_STRIP)
            mid += 1
            line.scale.x = 0.25 if f.kind == "building" else 0.12
            line.color = ColorRGBA(r=r, g=g, b=b, a=0.9)
            line.points = [Point(x=float(px), y=float(py), z=0.15) for px, py in pts]
            arr.markers.append(line)
            if f.kind in ("building", "landmark_area", "road", "drivable_area"):
                cx = sum(p[0] for p in f.coords) / len(f.coords)
                cy = sum(p[1] for p in f.coords) / len(f.coords)
                t = self._marker("labels", mid, Marker.TEXT_VIEW_FACING)
                mid += 1
                t.pose.position.x, t.pose.position.y = cx, cy
                t.pose.position.z = float(f.props.get("height", 1.0)) + 2.0
                t.scale.z = 2.2 if f.kind == "building" else 1.4
                t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                t.text = f.name
                arr.markers.append(t)
        for name, wp in self.waypoints.items():
            a = self._marker("waypoints", mid, Marker.ARROW)
            mid += 1
            import math
            a.pose.position.x, a.pose.position.y, a.pose.position.z = float(wp["x"]), float(wp["y"]), 0.2
            a.pose.orientation.z = math.sin(float(wp["yaw"]) / 2)
            a.pose.orientation.w = math.cos(float(wp["yaw"]) / 2)
            a.scale.x, a.scale.y, a.scale.z = 2.0, 0.4, 0.4
            a.color = ColorRGBA(r=0.1, g=0.8, b=1.0, a=1.0)
            arr.markers.append(a)
            t = self._marker("waypoint_labels", mid, Marker.TEXT_VIEW_FACING)
            mid += 1
            t.pose.position.x, t.pose.position.y, t.pose.position.z = float(wp["x"]), float(wp["y"]), 1.5
            t.scale.z = 1.0
            t.color = ColorRGBA(r=0.1, g=0.8, b=1.0, a=1.0)
            t.text = name
            arr.markers.append(t)
        return arr


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CampusMarkerPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
