# Road network and drivable corridor (Phase 4, step 5)

Date: 2026-11-29.

## Result: NOT BUILT

`python -m mapping.scripts.build_road_graph` exits with status 2: *no 'roads' layer: there are no verified campus road centrelines, so no graph is built.* No graph file was written; an empty one would be a placeholder.

## Why

A road graph needs centrelines (or edges) and widths for each internal road. Searching all the evidence gave:

| Source | Road information | Usable? |
|---|---|---|
| OpenStreetMap (snapshot 2026-11-29) | **Nothing inside the campus.** Only perimeter and public roads, without widths | No campus roads |
| GPS camera fixes | GPS-02 and GPS-16 photos show the camera at a road edge; GPS-07 and GPS-10 show a road with a barricade and a footpath | Points near *some* road; no direction, centreline or width |
| Scanned photographs | Kerbs, road surfaces, barricades, footpaths | No scale, position or heading |
| Google Maps screenshot | Internal roads clearly visible | **Not permitted** as a data source, and its scale is unknown |
| User-traced KML polygon | One unlabelled polygon | Not a road |
| Provisional simulation layout | Invented blockout | Not evidence |

Deriving roads from the screenshot, interpolating between camera positions, or adopting the provisional blockout would all invent geometry.

## Vehicle requirements the graph will be checked against

Values from `config/vehicle_dimensions.yaml`. The file is marked **PROVISIONAL**: the donor cart has not been measured.

| Quantity | Value | Use |
|---|---|---|
| Body width | 1.20 m | — |
| Footprint padding | 0.05 m each side | — |
| **Required corridor width** | **1.30 m** (body + 2 × padding) | Any road edge narrower than this is reported `TOO_NARROW` |
| Planner minimum turning radius | 3.2 m (1.65 m wheelbase / tan 30° = 2.86 m, plus 12 % margin) | Any bend with a smaller three-point circumradius is reported `SHARP_BEND` |
| Default speed for validation | 0.5 m/s | Scenario runs (step 11) |

These are the **minimum** checks. A corridor of 1.30 m leaves no lateral margin, so Nav2's inflation and the keep-out buffer (0.6 m in `generate_campus.py`) still apply on top. The validator treats any graph issue as a failure.

## What the graph builder does (tested on synthetic roads)

`scripts/build_road_graph.py`:
1. Reads `gis/roads.geojson` (LineString centrelines; `width_m` is mandatory and never assumed).
2. Converts them to the local ENU frame, snaps to a 1 cm grid, and nodes them at every intersection with shapely.
3. Builds a networkx graph whose nodes are junctions and ends, and whose edges carry length, width, source feature and confidence.
4. Reports nodes, edges, junctions, dead ends, components and total length, plus issues: `TOO_NARROW`, `SHARP_BEND`, `DISCONNECTED`.
5. Writes `graph/road_graph.geojson` and `graph/road_graph_summary.json`.

Unit tests (`mapping/tests/test_gis_pipeline.py`) cover:
- a T-junction (4 nodes, 3 edges, 1 junction, 160 m);
- a road 0.1 m narrower than the corridor;
- a 1.4 m-radius bend;
- a disconnected island;
- a missing width, which raises an error.

## What is needed to build it

1. **Centreline survey.** Walk or cycle every internal road the cart may use with a GNSS logger, RTK if possible, otherwise a phone app logging GPX with accuracy, along the road centre. Also log every junction centre for at least 60 s.
2. **Widths.** Kerb-to-kerb by tape or laser at every junction and at least every 25 m, together with kerb height and type (the YOLO classes DIVIDER / DIVIDER-2 / DIVIDER-3 describe the kerb types).
3. **Permissions.** Which roads the cart may use, and in which direction. This is a campus decision, not a mapping one.
4. Put the result in `mapping/source_data/survey/roads.geojson` (WGS 84 LineStrings with the required attributes, `width_m`, `confidence: VERIFIED_SURVEY` or `VERIFIED_GPS`, and a `verification_reference` naming the survey log). Then run `build_campus_geojson`, `build_road_graph` and `validate_gis_map`.

Alternatively, the team can map the campus roads in OpenStreetMap from imagery that is licensed for OSM tracing, such as the imagery offered in the iD editor. Updating `config/osm_selection.yaml` would then bring them in. Their confidence would be `ESTIMATED` until surveyed, which gives status GEOREFERENCED PRELIMINARY MAP.
