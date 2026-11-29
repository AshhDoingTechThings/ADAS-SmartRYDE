# Campus feature inventory (Phase 4, step 4)

Date: 2026-11-29. Layers: [`../gis/`](../gis/) (GeoJSON per layer, plus `vjit_campus_candidate.gpkg`). Build summary: [`../gis/build_summary.json`](../gis/build_summary.json). Validation: [`gis_validation.json`](gis_validation.json).

Every feature has the attributes `feature_id, feature_type, name, geometry_source, source_file, confidence, verification_status, measured_or_estimated, notes`. Confidence values are `VERIFIED_SURVEY / VERIFIED_GPS / VERIFIED_VISUAL / ESTIMATED / UNKNOWN`. The validator rejects any `VERIFIED_*` value without a `verification_reference`. **No feature is verified.**

## Layers that exist

| Layer | Features | Geometry source | Confidence | What it is good for |
|---|---|---|---|---|
| `campus_boundary` | 1 | OSM way 75444902 v4 (2024-06-26), 9 nodes | ESTIMATED | Rough site extent: 198 m × 385 m, about 5.2 ha. Tagged `building=university` in OSM, but it outlines the whole site, not a building. Its `operator=Anurag University` tag is not supported by any project evidence |
| `grounds` | 1 | OSM way 1015402350 v1 (2021-12-26), "VJIT Ground" | ESTIMATED | Approximate playground, 99 m × 104 m. It shares two corners with the outline, and its position conflicts with the screenshot (see [GEOREFERENCING_REPORT.md](GEOREFERENCING_REPORT.md)) |
| `context_roads` | 19 | OSM highways within 60 m of the outline | ESTIMATED | Orientation only. NH163 (trunk), perimeter and neighbouring roads. **Not cart routes.** No widths |
| `gps_camera_positions` | 19 (15 unique fixes) | Phone GNSS overlays on the document photographs | ESTIMATED (MEASURED, unverified) | Where photographs were taken. See [GPS_CONTROL_POINT_AUDIT.md](GPS_CONTROL_POINT_AUDIT.md) |

Roads that follow the outline's edges (from `context_roads`):

| OSM way | Type | Runs along | Length within 8 m of the edge |
|---|---|---|---|
| 363901889 | residential | **East edge**, from NH163 northwards past the campus | 383 m |
| 215349872 | unclassified | North edge | 189 m |
| 822076330 | residential (source: DigitalGlobe) | West edge of the southern part | 160 m |
| 215233491 | service, private | Leaves the east edge north-eastwards | 14 m |

The outline was evidently drawn between these roads. Whether way 363901889 is the campus's own eastern road or a public lane outside the wall cannot be decided from the evidence. GPS-02 and GPS-16, whose photographs show the camera at a road edge, lie 9–12 m inside the east edge of the outline. That is consistent with a road just inside, and equally with a misplaced edge.

**No OSM road crosses the campus interior** (the outline shrunk by 5 m). OSM has no internal campus roads, footpaths, buildings or trees.

## Layers with no evidence-based geometry (not created)

Empty or placeholder layer files are forbidden; the validator fails on one.

| Layer | Why it does not exist | What would create it |
|---|---|---|
| `roads` (drivable campus roads) | No licensed or surveyed source shows internal road centrelines or widths. The screenshot shows them, but deriving data from it is not permitted, and its scale is unknown | GNSS centreline survey plus tape widths, a campus CAD plan, or OSM edits made by the team from imagery licensed for OSM |
| `drivable_areas` | As above (parking, forecourts) | As above |
| `footpaths` | As above | As above |
| `buildings` | No footprints in OSM inside the outline; no plan | Campus plan, or a survey of building corners |
| `obstacles` (trees, poles, walls, barricades) | Visible in photographs, but no positions. Camera positions with no heading cannot place an object | Survey, or a georeferenced orthophoto |

## Named places, with evidence and without geometry

Names come from the app notes, captions and reverse-geocoded addresses on the photographs. No footprint or position of the place itself is known, only where a camera stood near it.

| Name | Evidence | Nearest camera fix (ENU x, y) |
|---|---|---|
| Main building (VIDYA JYOTHI INSTITUTE OF TECHNOLOGY signage) | GPS-01 photograph | −1.6, 17.5 (the facade is some distance north of the camera; direction not recorded) |
| D-Building | NoteCam notes on GPS-03 and GPS-05 | −50.0, 125.4 (GPS-05 is ±71 m) |
| "VJIT Canteen" | GPS Map Camera reverse-geocoded address on GPS-06 | −9.0, 104.4 (address lookup, not proof) |
| C-Block ("No Parking Zone near C-block") | Captions on GPS-07 / GPS-08 | 3.5, −142.1 (stale fix) |
| "Engineering Labs" | GPS Map Camera address on GPS-07 to GPS-12 | −142 to −150 (address lookup) |
| A-Block | NoteCam note on GPS-18 | −14.4, −121.5 (±20 m) |

## Visible on the screenshot but deliberately not mapped

For the record only; no geometry was taken from it. The local-only screenshot shows a grid of internal roads, building blocks with rooftop solar panels, a large open field, a basketball court, a quadrangle near the gate, the "VJIT Gate" label and NH163. These need a licensed or surveyed source before they can be mapped.

## Excluded source

`maps/source/user_traced_polygon_2024-11-21.kml/.geojson` is a hand-drawn polygon from a Google Earth project. Its provenance is the same Google imagery, it is self-overlapping, and it is unlabelled. It is not used as a feature. All 15 GPS fixes lie within or close to it, which suggests it outlines the area the team was interested in.
