"""Drivable-area model used for the hard constraints of local candidates.

Two inputs:
  * the graded keep-out mask of the PROVISIONAL simulation map (white = road, grey = 0.6 m buffer at
    footpaths/kerbs, black = keep-out) - read cell by cell, never re-interpreted;
  * ``config/drivable_geometry.yaml``: the status of that geometry plus no-bypass zones
    (intersections, crossings, entrances, blind corners) and passing areas.

Bypass decisions are DISABLED unless the geometry status is one of ``bypass_allowed_statuses``.
The simulation world's geometry is "SIMULATION_GROUND_TRUTH" (the Gazebo world is generated from
the same layout). The VJIT campus reference map is "VISUAL REFERENCE ONLY" and therefore never
authorises a bypass.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

from .geometry import point_in_polygon

ROAD, BUFFER, KEEPOUT, OUTSIDE = 0, 1, 2, 3


def read_pgm(path: Path) -> np.ndarray:
    data = Path(path).read_bytes()
    tokens: list[bytes] = []
    idx = 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b"#":
            idx = data.index(b"\n", idx) + 1
            continue
        end = idx
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[idx:end])
        idx = end
    idx += 1
    if tokens[0] != b"P5":
        raise ValueError("not a binary PGM")
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)


class DrivableGrid:
    """Cell classes from the graded keep-out mask (row 0 = map origin y)."""

    def __init__(self, classes: np.ndarray, resolution: float, origin: tuple[float, float]):
        self.cls = classes
        self.res = float(resolution)
        self.ox, self.oy = float(origin[0]), float(origin[1])

    @classmethod
    def from_mask_yaml(cls, yaml_path: str) -> "DrivableGrid":
        y = yaml.safe_load(Path(yaml_path).read_text())
        img = read_pgm(Path(yaml_path).parent / y["image"])[::-1, :].astype(int)
        classes = np.full(img.shape, KEEPOUT, dtype=np.int8)
        classes[img >= 250] = ROAD
        classes[(img > 5) & (img < 250)] = BUFFER
        return cls(classes, float(y["resolution"]), (y["origin"][0], y["origin"][1]))

    @classmethod
    def from_array(cls, classes: np.ndarray, resolution: float, origin: tuple[float, float]) -> "DrivableGrid":
        return cls(np.asarray(classes, dtype=np.int8), resolution, origin)

    def classify(self, xy: np.ndarray) -> np.ndarray:
        xy = np.atleast_2d(xy)
        c = np.floor((xy[:, 0] - self.ox) / self.res).astype(int)
        r = np.floor((xy[:, 1] - self.oy) / self.res).astype(int)
        inside = (r >= 0) & (r < self.cls.shape[0]) & (c >= 0) & (c < self.cls.shape[1])
        out = np.full(len(xy), OUTSIDE, dtype=np.int8)
        out[inside] = self.cls[r[inside], c[inside]]
        return out

    def lateral_free(self, origin: np.ndarray, normal: np.ndarray, max_dist: float = 8.0, step: float = 0.05) -> float:
        """Distance from ``origin`` along ``normal`` until the first non-ROAD cell."""
        d = np.arange(0.0, max_dist + step, step)
        pts = origin[None, :] + normal[None, :] * d[:, None]
        bad = np.nonzero(self.classify(pts) != ROAD)[0]
        return float(d[bad[0]]) if len(bad) else max_dist


@dataclass
class Zone:
    name: str
    kind: str                        # INTERSECTION | CROSSING | ENTRANCE | BLIND_CORNER | PASSING_AREA
    polygon: np.ndarray


@dataclass
class GeometryConfig:
    status: str = "UNKNOWN"
    source: str = ""
    real_world_validated: bool = False
    bypass_allowed_statuses: list[str] = field(default_factory=lambda: ["SIMULATION_GROUND_TRUTH", "SURVEYED"])
    lane_policy: str = "SHARED_CARRIAGEWAY"
    max_offset_outside_passing_area: float = 0.5
    no_bypass_zones: list[Zone] = field(default_factory=list)
    passing_areas: list[Zone] = field(default_factory=list)

    @property
    def bypass_allowed(self) -> bool:
        return self.status in self.bypass_allowed_statuses

    @classmethod
    def load(cls, path: str) -> "GeometryConfig":
        if not path or not Path(path).exists():
            return cls(status="MISSING", source=f"{path!r} not found")
        d = yaml.safe_load(Path(path).read_text())

        def zones(items) -> list[Zone]:
            out = []
            for z in items or []:
                if "polygon" in z:
                    poly = np.asarray(z["polygon"], dtype=float)
                else:
                    cx, cy, r = float(z["center"][0]), float(z["center"][1]), float(z["radius"])
                    a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
                    poly = np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])
                out.append(Zone(str(z["name"]), str(z.get("kind", "ZONE")), poly))
            return out

        return cls(status=str(d.get("status", "UNKNOWN")), source=str(d.get("source", "")),
                   real_world_validated=bool(d.get("real_world_validated", False)),
                   bypass_allowed_statuses=list(d.get("bypass_allowed_statuses",
                                                      ["SIMULATION_GROUND_TRUTH", "SURVEYED"])),
                   lane_policy=str(d.get("lane_policy", "SHARED_CARRIAGEWAY")),
                   max_offset_outside_passing_area=float(d.get("max_offset_outside_passing_area", 0.5)),
                   no_bypass_zones=zones(d.get("no_bypass_zones")), passing_areas=zones(d.get("passing_areas")))

    def zones_hit(self, pts: np.ndarray, margin_pts: Optional[np.ndarray] = None) -> list[str]:
        hits = []
        for z in self.no_bypass_zones:
            if np.any(point_in_polygon(pts, z.polygon)):
                hits.append(f"{z.kind}:{z.name}")
        return hits

    def in_passing_area(self, pts: np.ndarray) -> np.ndarray:
        if not self.passing_areas:
            return np.zeros(len(pts), dtype=bool)
        m = np.zeros(len(pts), dtype=bool)
        for z in self.passing_areas:
            m |= point_in_polygon(pts, z.polygon)
        return m
