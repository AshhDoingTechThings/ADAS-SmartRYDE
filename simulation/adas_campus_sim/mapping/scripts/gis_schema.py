"""Attribute schema shared by the GIS builder, road graph, occupancy export and validator."""

from __future__ import annotations

import json
from pathlib import Path

from mapping.scripts.transform_coordinates import MAPPING_DIR

GIS_DIR = MAPPING_DIR / "gis"
GPKG_NAME = "vjit_campus_candidate.gpkg"

REQUIRED_ATTRIBUTES = (
    "feature_id",
    "feature_type",
    "name",
    "geometry_source",
    "source_file",
    "confidence",
    "verification_status",
    "measured_or_estimated",
    "notes",
)
CONFIDENCE = ("VERIFIED_SURVEY", "VERIFIED_GPS", "VERIFIED_VISUAL", "ESTIMATED", "UNKNOWN")
MEASURED_OR_ESTIMATED = ("MEASURED", "ESTIMATED", "UNKNOWN")

# Layer name -> allowed geometry types. Only layers with at least one feature are written.
LAYERS = {
    "campus_boundary": ("Polygon",),
    "roads": ("LineString",),  # drivable campus roads: centreline + width_m
    "drivable_areas": ("Polygon",),
    "footpaths": ("LineString", "Polygon"),
    "buildings": ("Polygon",),
    "obstacles": ("Point", "LineString", "Polygon"),
    "grounds": ("Polygon",),
    "context_roads": ("LineString",),  # public / outside roads, never part of the cart network
    "gps_camera_positions": ("Point",),
}
# Layers that the road graph and occupancy grid may use as drivable geometry.
DRIVABLE_LAYERS = ("roads", "drivable_areas")


def layer_path(layer: str, gis_dir: Path = GIS_DIR) -> Path:
    return gis_dir / f"{layer}.geojson"


def read_layer(layer: str, gis_dir: Path = GIS_DIR) -> dict | None:
    p = layer_path(layer, gis_dir)
    return json.loads(p.read_text()) if p.exists() else None


def write_layer(layer: str, features: list[dict], metadata: dict, gis_dir: Path = GIS_DIR) -> Path:
    """Write one layer as RFC 7946 GeoJSON (WGS 84 lon/lat). Deterministic output."""
    if not features:
        raise ValueError(f"refusing to write empty layer {layer!r}")
    gis_dir.mkdir(parents=True, exist_ok=True)
    fc = {
        "type": "FeatureCollection",
        "name": layer,
        "metadata": metadata,
        "features": sorted(features, key=lambda f: f["properties"]["feature_id"]),
    }
    p = layer_path(layer, gis_dir)
    p.write_text(json.dumps(fc, indent=1, sort_keys=True, ensure_ascii=False) + "\n")
    return p


def round_coords(coords, nd: int = 7):
    """Round lon/lat to 1e-7 deg (about 1 cm), the precision OSM stores."""
    if isinstance(coords[0], (int, float)):
        return [round(float(c), nd) for c in coords]
    return [round_coords(c, nd) for c in coords]
