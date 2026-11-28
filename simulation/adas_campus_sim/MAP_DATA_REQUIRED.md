# Map data required to build an accurate VJIT campus

The current world, `worlds/vjit_campus_provisional.sdf`, and the generated maps are a **PROVISIONAL blockout — NOT AN ACCURATE VJIT MAP**. Road layout, building positions, sizes and names were invented as placeholders so the software pipeline could be tested. No real coordinates are implied, and the simulated GNSS datum is set to lat 0 / lon 0.

No genuine georeferenced VJIT map was found on this machine (details in `PROJECT_AUDIT.md` §2). To replace the blockout, supply **at least one** primary geometry source plus the control points.

## 1. Primary geometry source (in order of preference)

| # | Source | Accepted formats | Minimum quality |
|---|---|---|---|
| A | **Drone orthophoto** of the drivable campus area (best) | GeoTIFF (`.tif`) with embedded CRS, or JPG/PNG + world file (`.tfw/.jgw/.pgw`) + `.prj` | ≤ 5 cm/pixel ground sampling distance; georeferenced to ≥ 4 surveyed ground control points |
| B | Official **site plan / master plan** from the college estate office | DWG/DXF (CAD) in metres, or a scanned PDF at 1:500–1:1000 with a scale bar | must show road edges, building footprints and the north arrow; dimensions in metres |
| C | **Traced vector data** (QGIS, Google Earth Pro, JOSM) | GeoJSON (WGS84), KML/KMZ, Shapefile (`.shp`+`.dbf`+`.shx`+`.prj`), OSM XML | traced over a licensed, georeferenced base (your own drone imagery, or a source whose licence permits derived data) |
| D | **Measured survey** with tape and wheel or total station | spreadsheet (CSV) of points in metres from a known corner + sketch | road widths ±5 cm, building corners ±10 cm |

> Google Maps / Google Earth screenshots (like those in `OneDrive/Documents/vjit datasets/`) are **not acceptable**: they are not georeferenced, carry no scale, and Google's terms prohibit deriving map data from them. OpenStreetMap data can be used under its ODbL licence, but campus interiors are usually incomplete there.

## 2. Ground control / datum

* **≥ 4 GPS control points** spread across the campus (corners of the drivable area), each with latitude, longitude and ellipsoidal height. Use RTK GNSS or a DGPS survey for ±2–5 cm accuracy; phone GPS (±3–10 m) is **not** sufficient.
* One of them, near the campus centre, becomes the simulation **datum** (the ENU origin). Record its exact coordinates in the GeoJSON `properties.datum`.
* State the coordinate reference system of every source (for example EPSG:4326 WGS84, or EPSG:32644 UTM zone 44N, which covers Hyderabad).

## 3. Attributes per feature

Fill these in `maps/campus_layout.template.geojson` (copy it to `maps/vjit_campus_layout.geojson`):

| Feature kind | Geometry | Required attributes |
|---|---|---|
| `road` | centreline LineString | `width` (m, edge to edge, measured at several points), `surface` |
| `drivable_area` | Polygon | parking areas, drop-off bays, junction aprons |
| `footpath` | LineString + `width`, or Polygon | marks non-drivable pedestrian areas |
| `building` | footprint Polygon | `name` (A-BLOCK, B-BLOCK, C-BLOCK, D-BLOCK, E-BLOCK, N-BLOCK, S-BLOCK, CANTEEN …), `height` (m) |
| `wall` | LineString | compound walls and hedges: `width`, `height`, `style` |
| `pole` / `tree` | Point | lamp posts, bollards, tree trunks: `radius`, `height` |
| `landmark_area` | Polygon | basketball court, lawns, restricted zones |
| `speed_breaker` | LineString across the road | `height`, `width` (recorded now; simulated later) |
| waypoints | (in `config/campus_waypoints.yaml`) | gate and drop-off points with heading, e.g. A-BLOCK entrance → C-BLOCK entrance |

Also useful: entrance and gate positions and widths, one-way restrictions, typical parking locations, the locations of the training-photo spots, and speed-breaker positions.

## 4. What I will do with it (documented pipeline)

1. Keep the source files unmodified in `maps/source/` with their provenance (who, when, device, CRS, licence).
2. In QGIS: georeference (if needed), then trace or clean roads, buildings, footpaths and walls; export **GeoJSON in EPSG:4326**.
   KML/KMZ can be converted with `python scripts/import_kml.py <file.kml> --datum LAT,LON`, which tags every feature `verified:false, kind:unclassified` for manual classification.
3. Set `"coordinate_frame": "WGS84"` and the surveyed `"datum"`, and mark surveyed features `"verified": true`.
4. Generate the world and maps (exact geodetic→ECEF→ENU transform, WGS84 ellipsoid):
   ```bash
   python scripts/generate_campus.py --layout maps/vjit_campus_layout.geojson \
       --world-file worlds/vjit_campus.sdf --map-dir maps/vjit_map --world-name vjit_campus
   python scripts/validate_map.py --layout maps/vjit_campus_layout.geojson --map-dir maps/vjit_map
   ```
5. Put the surveyed datum into the world's `<spherical_coordinates>` (done automatically from `properties.datum`), so the simulated GNSS reports real coordinates.
6. Surveyed and approximate geometry stay distinguishable through the `verified` flag. The RViz banner disappears only when the layout's top-level `verified` is `true`.

## 5. Your KML trace (found during the audit)

`maps/source/user_traced_polygon_2024-11-21.kml` is one unlabelled, hand-drawn polygon with 13 vertices near 17.3456 N, 78.3240 E, about 73 m × 300 m, self-overlapping. It was imported (`maps/source/*.geojson`, `*.enu.geojson`) only to prove the conversion pipeline. It is **not** treated as the VJIT road layout, because it has no names, widths, buildings or survey basis. If it is a traced campus road centreline, tell me which road it is and add its measured width; it can then be used as a `road` feature.

## 6. Phase 4 evidence audit (2026-11-29)

The Phase 4 mapping pipeline in [`mapping/`](mapping/README.md) has reviewed every available source. Its status is **VISUAL REFERENCE ONLY**:
* 15 unique GPS fixes from the Green Campus document. They are camera positions, not control points.
* OpenStreetMap holds only a coarse site outline and the perimeter roads. It has no internal roads or buildings.
* The screenshot is not usable as a source.

The requirements above are unchanged. The quickest unblocking items are a campus plan (section 1) or a GNSS centreline survey with tape widths (see `mapping/reports/ROAD_NETWORK_REPORT.md`).
