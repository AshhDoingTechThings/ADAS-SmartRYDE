# VJIT campus mapping (Phase 4): georeferencing and digital map reconstruction

A reproducible GIS → ROS map pipeline for the real VJIT campus (Moinabad, Hyderabad), built only from evidence that exists and may be used.

## Status (2026-11-29): **VISUAL REFERENCE ONLY**

Computed by `scripts/validate_gis_map.py` and re-checked in CI: *no drivable geometry exists.*

| Found | Not found |
|---|---|
| 15 unique phone GPS fixes (camera positions, 2–71 m or unknown accuracy) transcribed from the Green Campus document | Any survey, campus plan, licensed imagery or ground control |
| An ODbL OpenStreetMap snapshot: coarse campus outline, "VJIT Ground", perimeter and public roads | Any internal campus road, footpath, building or obstacle in a usable source |
| A verified CRS / local ENU setup that matches the simulator to the nanometre | A defensible georeference of the Google Maps screenshot (no scale, no control, licence forbids derived data) |

Consequently no road graph, occupancy grid, Gazebo world or Nav2 configuration was generated for a candidate map, and no scenario was run against one. **The provisional world and maps on `main` are unchanged.** Every tool needed for those steps is implemented and unit-tested. They refuse to run on the real data rather than produce placeholders, and run as soon as a `roads` layer exists. This work lives on the feature branch `feature/vjit-campus-georeferencing`.

## Reports

| Report | Content |
|---|---|
| [GPS_CONTROL_POINT_AUDIT.md](reports/GPS_CONTROL_POINT_AUDIT.md) | Every GPS overlay: transcription, OCR cross-check, duplicates, stale fix, plausibility, usability |
| [GEOREFERENCING_REPORT.md](reports/GEOREFERENCING_REPORT.md) | Why the screenshot is visual-only; CRS choice (EPSG:4326 / EPSG:32644 / local ENU) with measured checks |
| [CAMPUS_FEATURE_INVENTORY.md](reports/CAMPUS_FEATURE_INVENTORY.md) | Every GIS feature and its source; missing layers and what would create them |
| [ROAD_NETWORK_REPORT.md](reports/ROAD_NETWORK_REPORT.md) | Road graph not built; vehicle corridor requirements; survey specification |
| [MAP_ACCURACY_REPORT.md](reports/MAP_ACCURACY_REPORT.md) | Accuracy per layer, acceptance levels, integration status (steps 7–11) |
| [MAPPING_LIMITATIONS.md](reports/MAPPING_LIMITATIONS.md) | Limitations, undelivered scope with reasons, licences |

Figure (rendered from the real data): [reports/figures/gps_control_points.png](reports/figures/gps_control_points.png).

## Layout

```text
mapping/
├── config/          local_frame.yaml (CRS, ENU origin), osm_selection.yaml (reviewed OSM elements)
├── source_data/     gps_control_points.csv (transcribed), osm/osm_snapshot_2026-11-29.json (ODbL)
│                    [survey/<layer>.geojson goes here when surveyed features exist]
├── gis/             <layer>.geojson (EPSG:4326) + vjit_campus_candidate.gpkg (authoritative), build_summary.json
├── reports/         the reports above, gps_audit.json, gis_validation.json, figures/
├── scripts/         extract_gps_evidence, transform_coordinates, build_campus_geojson, build_road_graph,
│                    generate_occupancy_grid, validate_gis_map (+ gis_schema)
└── tests/           35 unit tests (no raw evidence, ROS or GDAL needed)
```

`graph/` and `rasters/` are created by `build_road_graph` and `generate_occupancy_grid` once road data exists. They are absent now on purpose. Raw evidence (PDF, page renders, crops, screenshot) stays in `simulation/real_world_data/` (git-ignored).

## Run

```bash
cd simulation/adas_campus_sim && source scripts/env.sh
python3 -m mapping.scripts.transform_coordinates --check        # CRS / ENU checks
python3 -m mapping.scripts.extract_gps_evidence                 # GPS audit + figure (add --ocr <crops> for OCR)
python3 -m mapping.scripts.build_campus_geojson                 # GIS layers + GeoPackage (needs ogr2ogr for the .gpkg)
python3 -m mapping.scripts.build_road_graph                     # exit 2 today: no roads layer
python3 -m mapping.scripts.validate_gis_map                     # PASS, status VISUAL REFERENCE ONLY
python3 -m pytest mapping/tests
```

## Adding real data

1. Survey (see ROAD_NETWORK_REPORT.md): write `source_data/survey/roads.geojson` (and `buildings`, `footpaths`, `obstacles`, `drivable_areas` as available). Use WGS 84 lon/lat, the required attributes `feature_id, feature_type, name, geometry_source, source_file, confidence, verification_status, measured_or_estimated, notes`, plus `width_m` for roads, `height_m` for buildings, and a `verification_reference` for anything `VERIFIED_*`.
2. Add surveyed control points to `source_data/gps_control_points.csv`, using a feature type with `_POSITION_VERIFIED`.
3. Rebuild and validate, then generate the candidate world beside the provisional one:
   ```bash
   python3 -m mapping.scripts.build_campus_geojson && python3 -m mapping.scripts.build_road_graph && python3 -m mapping.scripts.validate_gis_map
   python3 -m mapping.scripts.generate_occupancy_grid --out-layout maps/vjit_campus_candidate_layout.geojson \
       --map-dir maps/vjit_candidate_map --world-file worlds/vjit_campus_candidate.sdf
   ```
4. Run the 12 scenarios at 0.5 m/s with a separate candidate launch configuration, and report each one individually.

## Safety

Offline GIS work only. Nothing here touches GPIO, steering, accelerator or brake actuators, or moves a vehicle.

## Licences

Layers derived from OpenStreetMap (`campus_boundary`, `grounds`, `context_roads`, and the snapshot): **© OpenStreetMap contributors, ODbL 1.0**. The Google Maps screenshot is not redistributed and no geometry was derived from it.
