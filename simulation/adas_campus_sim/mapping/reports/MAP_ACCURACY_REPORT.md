# Map accuracy and acceptance status (Phase 4)

Date: 2026-11-29. Machine-readable: [`gis_validation.json`](gis_validation.json).

## Status: **VISUAL REFERENCE ONLY**

The status is computed by `validate_gis_map.py` from the layers, and CI re-checks it on every push. The reason given: *no drivable geometry (roads / drivable_areas) exists.* The pipeline, coordinate frames and validation all work, but there is no campus map a vehicle could navigate, and no evidence of the accuracy required to make one.

## Accuracy by layer

| Layer | Positional accuracy | How established | Check points / RMSE |
|---|---|---|---|
| `campus_boundary` (OSM) | **Unknown.** Coarse 9-node sketch; source not recorded | Consistent with the GPS fixes: all 15 lie inside, 9.4–56.6 m from the edge. Consistency is not accuracy | None |
| `grounds` (OSM) | **Unknown, possibly tens of metres off.** It conflicts with the field position on the screenshot | Visual comparison only | None |
| `context_roads` (OSM) | Unknown. Some traced from DigitalGlobe imagery | — | None |
| `gps_camera_positions` | Stated 2.1–8.2 m (9 fixes), 20.1 m and 71.3 m (one each), not stated (4). The GPS Map Camera fixes include a stale fix | Phone app overlays, transcribed and OCR-cross-checked | None (no repeated or independent measurement) |

**No RMSE is reported anywhere.** An RMSE needs check points measured independently and more accurately than the map; none exist.

## Acceptance levels and what each needs

| Status | Requirement (all automated except the survey itself) | Met? |
|---|---|---|
| VISUAL REFERENCE ONLY | — | **Current** |
| GEOREFERENCED PRELIMINARY MAP | `roads` / `drivable_areas` with real widths from a permitted source, connected road graph with no `TOO_NARROW` / `SHARP_BEND` issues | No: no road source |
| METRIC CAMPUS MAP WITH PARTIAL VERIFICATION | As above, plus some drivable features `VERIFIED_*` with a `verification_reference`. Suggested threshold: check-point horizontal RMSE ≤ 1.0 m on at least 3 independent points | No |
| SURVEY-VERIFIED CAMPUS MAP | Every drivable feature `VERIFIED_SURVEY`. Suggested threshold: RTK check-point RMSE ≤ 0.3 m, widths within ±0.1 m | No |

The thresholds are recommendations for a 1.2 m-wide cart at 0.5 m/s with a 0.6 m keep-out buffer. A 1 m map error would consume most of the lateral margin on a 3–4 m campus road.

## Consequence for integration (steps 7–11)

* **No candidate occupancy grid, keep-out mask, Gazebo world or Nav2 configuration was generated.** `generate_occupancy_grid.py` exits with status 2 (nothing drivable). Producing them from the boundary alone would be a placeholder world.
* **The 12 scenarios were not run against a candidate map**, because none exists. They were not re-run on the provisional map for this phase either: that would test nothing new. **No scenario is reported as passed.**
* The provisional world, maps and waypoints on `main` are **unchanged** and remain the simulation default.
* Mission Control was not changed. A mapping-information panel would currently show only "VISUAL REFERENCE ONLY", and the provisional-map warnings already shown are correct.

When a `roads` layer exists, the integration path is ready and tested:

```bash
python -m mapping.scripts.build_campus_geojson && python -m mapping.scripts.build_road_graph && python -m mapping.scripts.validate_gis_map
python -m mapping.scripts.generate_occupancy_grid --out-layout maps/vjit_campus_candidate_layout.geojson \
    --map-dir maps/vjit_candidate_map --world-file worlds/vjit_campus_candidate.sdf
```

This uses the simulator's own `generate_campus.py`, writing new files beside the provisional ones and never over them. The scenarios then run at 0.5 m/s with a separate launch configuration.
