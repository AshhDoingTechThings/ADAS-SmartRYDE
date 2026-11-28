"""Campus map: GeoJSON layout, Nav2 map rasters, waypoints and the drivable-area check.

Nothing here is hard-coded: geometry comes from maps/provisional_campus_layout.geojson,
rasters and their origin/resolution from the map_server YAML files, waypoints from
config/campus_waypoints.yaml and the vehicle/sensor geometry from the existing configs.
The GeoJSON frame (LOCAL_ENU_METRES) is the simulation ``map`` frame, so map
coordinates are used directly; raster pixels are converted with origin/resolution.
"""
from __future__ import annotations

import io
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from PIL import Image

from ..config.interfaces import InterfaceConfig
from ..schemas.system import (
    Bounds,
    MapMetadata,
    MapRaster,
    Route,
    SensorGeometry,
    SensorMount,
    VehicleGeometry,
    Waypoint,
)

PROVISIONAL_WARNING = "PROVISIONAL MAP — NOT A SURVEYED VJIT CAMPUS MAP"
KEEPOUT_FREE = 254          # campus_geometry.KEEPOUT_FREE: drivable road / area


def read_pgm(path: Path) -> np.ndarray:
    """Binary (P5) 8-bit PGM -> array with row 0 = TOP of the image (as stored)."""
    data = path.read_bytes()
    if not data.startswith(b"P5"):
        raise ValueError(f"{path.name}: not a binary P5 PGM")
    fields: list[bytes] = []
    i = 2
    while len(fields) < 3:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        fields.append(data[i:j])
        i = j
    w, h, maxval = (int(f) for f in fields)
    if maxval > 255:
        raise ValueError(f"{path.name}: 16-bit PGM not supported")
    i += 1  # single whitespace after maxval
    return np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)


@dataclass(frozen=True)
class Raster:
    name: str
    pixels: np.ndarray        # row 0 = top
    resolution: float
    origin_x: float
    origin_y: float
    description: str

    @property
    def height(self) -> int:
        return int(self.pixels.shape[0])

    @property
    def width(self) -> int:
        return int(self.pixels.shape[1])

    def to_cell(self, x: float, y: float) -> tuple[int, int] | None:
        col = math.floor((x - self.origin_x) / self.resolution)
        row_from_bottom = math.floor((y - self.origin_y) / self.resolution)
        row = self.height - 1 - row_from_bottom
        if 0 <= row < self.height and 0 <= col < self.width:
            return row, col
        return None

    def png(self) -> bytes:
        buf = io.BytesIO()
        Image.fromarray(self.pixels).save(buf, format="PNG", optimize=True)
        return buf.getvalue()

    def meta(self) -> MapRaster:
        return MapRaster(name=self.name, url=f"/api/map/layers/{self.name}.png", resolution=self.resolution,
                         origin_x=self.origin_x, origin_y=self.origin_y, width_px=self.width, height_px=self.height,
                         width_m=round(self.width * self.resolution, 3),
                         height_m=round(self.height * self.resolution, 3), description=self.description)


def _load_raster(name: str, yaml_path: Path, description: str) -> Raster:
    meta = yaml.safe_load(yaml_path.read_text())
    pixels = read_pgm(yaml_path.parent / meta["image"])
    if int(meta.get("negate", 0)):
        pixels = 255 - pixels
    return Raster(name, pixels, float(meta["resolution"]), float(meta["origin"][0]), float(meta["origin"][1]),
                  description)


class MapService:
    def __init__(self, workspace: Path, cfg: InterfaceConfig) -> None:
        a = cfg.assets
        self._cfg = cfg
        self.geojson: dict[str, Any] = json.loads((workspace / a.geojson).read_text())
        props = self.geojson.get("properties", {})
        if props.get("coordinate_frame") != "LOCAL_ENU_METRES":
            raise ValueError("dashboard map view needs a LOCAL_ENU_METRES layout (map frame metres)")
        self.occupancy = _load_raster("occupancy", workspace / a.occupancy_map_yaml,
                                      "Nav2 static map (AMCL localisation): black = static obstacle")
        self.keepout = _load_raster("keepout", workspace / a.keepout_mask_yaml,
                                    "Nav2 keep-out mask: white = drivable, grey = buffer, black = keep-out")
        self._pngs: dict[str, bytes] = {}
        wp = yaml.safe_load((workspace / a.waypoints).read_text())
        self.waypoints = {n: (float(v["x"]), float(v["y"]), float(v.get("yaw", 0.0)))
                          for n, v in wp["waypoints"].items()}
        self.routes = [Route(name=n, start=r["start"], goal=r["goal"]) for n, r in wp.get("routes", {}).items()
                       if isinstance(r.get("start"), str) and isinstance(r.get("goal"), str)]
        self.provisional = bool(wp.get("provisional", True)) or props.get("verified") is False
        self._vehicle = yaml.safe_load((workspace / a.vehicle).read_text())["vehicle"]
        self._sensors = yaml.safe_load((workspace / a.sensors).read_text())
        safety = yaml.safe_load((workspace / a.safety).read_text())
        self.localization_max_std = float(safety["safety_supervisor"]["ros__parameters"]["localization_max_std"])

    # ----------------------------------------------------------------- queries
    def layer_png(self, name: str) -> bytes:
        raster = {"occupancy": self.occupancy, "keepout": self.keepout}[name]
        if name not in self._pngs:
            self._pngs[name] = raster.png()
        return self._pngs[name]

    def drivable(self, x: float, y: float, radius: float = 0.0) -> tuple[bool, str]:
        """True if every keep-out cell within ``radius`` is fully drivable and the static map is free."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return False, "coordinates are not finite"
        k = self.keepout
        centre = k.to_cell(x, y)
        if centre is None:
            return False, "outside the map"
        r_cells = math.ceil(radius / k.resolution)
        row0, col0 = centre
        for dr in range(-r_cells, r_cells + 1):
            for dc in range(-r_cells, r_cells + 1):
                if (dr * dr + dc * dc) * k.resolution ** 2 > radius ** 2 + 1e-9:
                    continue
                r, c = row0 + dr, col0 + dc
                if not (0 <= r < k.height and 0 <= c < k.width) or k.pixels[r, c] != KEEPOUT_FREE:
                    return False, (f"not inside the validated drivable area (keep-out mask) within "
                                   f"{radius:.1f} m of the target")
        occ = self.occupancy.to_cell(x, y)
        if occ is None or self.occupancy.pixels[occ] < 128:
            return False, "target cell is occupied in the static map"
        return True, "inside the validated drivable area"

    def bounds(self) -> Bounds:
        k = self.keepout
        return Bounds(min_x=k.origin_x, min_y=k.origin_y, max_x=round(k.origin_x + k.width * k.resolution, 3),
                      max_y=round(k.origin_y + k.height * k.resolution, 3))

    def metadata(self) -> MapMetadata:
        props = self.geojson.get("properties", {})
        radius = self._cfg.navigation.goal_clearance_radius_m
        v, s = self._vehicle, self._sensors

        def mount(name: str, m: list[float]) -> SensorMount:
            return SensorMount(name=name, x=float(m[0]), y=float(m[1]), z=float(m[2]), yaw=float(m[5]))

        sensors = SensorGeometry(
            lidar=mount("lidar", s["lidar"]["mount"]), lidar_range_max=float(s["lidar"]["range_max"]),
            lidar_angle_min=float(s["lidar"]["min_angle_rad"]), lidar_angle_max=float(s["lidar"]["max_angle_rad"]),
            camera=mount("camera", s["camera"]["mount"]), camera_hfov_rad=float(s["camera"]["horizontal_fov_rad"]),
            ultrasonic=[mount(u["name"], u["mount"]) for u in s["ultrasonic"]["sensors"]],
            ultrasonic_range_max=float(s["ultrasonic"]["range_max"]),
            ultrasonic_fov_rad=float(s["ultrasonic"]["field_of_view_rad"]))
        return MapMetadata(
            frame=self._cfg.frames.map, title=str(props.get("title", "")), provisional=self.provisional,
            warning=PROVISIONAL_WARNING, bounds=self.bounds(), occupancy=self.occupancy.meta(),
            keepout=self.keepout.meta(),
            waypoints=[Waypoint(name=n, x=x, y=y, yaw=yaw, drivable=self.drivable(x, y, radius)[0])
                       for n, (x, y, yaw) in self.waypoints.items()],
            routes=self.routes,
            vehicle=VehicleGeometry(
                provisional=bool(v.get("provisional", True)), wheelbase=float(v["wheelbase"]),
                body_length=float(v["body_length"]), body_width=float(v["body_width"]),
                rear_overhang=float(v["rear_overhang"]), track_front=float(v["track_front"]),
                track_rear=float(v["track_rear"]), wheel_radius=float(v["wheel_radius"]),
                roof_height=float(v["roof_height"]), max_speed=float(v["max_speed"]),
                max_steering_angle_deg=float(v["max_steering_angle_deg"])),
            sensors=sensors, localization_max_std_m=self.localization_max_std, geojson=self.geojson)
