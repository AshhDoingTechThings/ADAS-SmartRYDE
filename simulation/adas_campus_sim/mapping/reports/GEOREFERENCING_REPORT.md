# Georeferencing and coordinate systems (Phase 4, steps 2 and 3)

Date: 2026-11-29.

## Decision

**The Google Maps screenshot was not georeferenced.** It remains a **visual reference only**: kept locally in `simulation/real_world_data/google_maps_screenshot/` (git-ignored), never published, and never used as a source of geometry. No control-point table, residuals or RMSE are reported, because no transformation was fitted. Fitting one against the references available would have produced an RMSE that looks precise while measuring nothing.

## The screenshot

| Property | Observation |
|---|---|
| Image | 738 × 1600 px phone screenshot of the Google Maps app (satellite layer), taken 2026-11-29 |
| Coverage | VJIT campus, from the road north of the Civil Engineering building to NH163 and the "VJIT Gate" label in the south |
| Scale bar | **None visible.** The scale is unknown and is not claimed |
| North | No compass is shown. Google Maps hides the compass when the map is north-up, which is likely but not provable from the image. NH163 runs at about 39° to the image horizontal; in OSM it runs at about 41° to east. This is consistent with north-up but is not a measurement |
| Obstructions | The search bar, category chips, buttons, labels and bottom navigation cover roughly a quarter of the image. Labels sit on top of buildings |
| Private content | The status bar and the signed-in account avatar. A further reason not to publish it |
| Licence | Google's Maps/Earth terms do not allow tracing or digitising map content to create a separate dataset, as recorded in `MAP_DATA_REQUIRED.md`. **No roads, kerbs or buildings were traced from it**, even though they are visible |

## Could it be georeferenced? Candidate control points

A defensible georeference needs at least 4 well-distributed control points, each visible in the image **and** known in a ground coordinate system with better accuracy than the result is meant to have, plus independent check points. Two candidate sources exist:

| Candidate | Visible in the screenshot? | Known accurately on the ground? | Verdict |
|---|---|---|---|
| The 15 GPS fixes ([GPS_CONTROL_POINT_AUDIT.md](GPS_CONTROL_POINT_AUDIT.md)) | **No.** They are camera positions with no marked feature | 2–8 m stated for 9; unknown or worse for 6 | Not control points |
| OpenStreetMap features (NH163, service roads east of the campus, the campus outline, "VJIT Ground") | Some roads, yes. Matching them is ambiguous because the OSM campus has no internal detail | **Unknown.** No survey source tag on the campus features; nearby roads were traced from DigitalGlobe imagery of unknown registration | Not reliable enough. One inconsistency was found (below) |

**OSM inconsistency.** OSM places "VJIT Ground" (way 1015402350, about 100 m × 105 m) at the north-west corner of its campus outline, sharing two corner nodes with it. In the screenshot, the open field of that size is in the middle of the west side, below the Civil Engineering buildings; the north-west corner holds buildings. The two sources cannot both be right, and nothing available independently decides between them. An image warped to OSM would therefore inherit an error of unknown size, possibly tens of metres.

**Conclusion:** there are no control points of known accuracy. The scale is unknown, and licensing forbids using the result as a geometry source anyway. Georeferencing is **not justified**.

## What would allow real georeferencing

1. **A licensed base image or plan.** A drone orthophoto flown with campus permission, or the campus site plan / CAD layout from the VJIT estates office (ideally with dimensions or coordinates).
2. **Surveyed ground control.** At least 6 control points at identifiable permanent features (kerb corners, gate posts, building corners) spread over the campus, plus at least 3 independent check points, measured by RTK GNSS (better than 5 cm) or, failing that, phone GNSS averaged for 2–3 minutes each. Record them in `source_data/gps_control_points.csv` as `ROAD_REFERENCE` / `BUILDING_REFERENCE` / `VERIFIED_LANDMARK`.
3. Fit an affine (or similarity) transform in EPSG:32644, report per-point residuals and RMSE on control **and** check points, and accept only if the check-point RMSE is at most 1 m for navigation use.

## Coordinate systems (step 3)

Configuration: [`config/local_frame.yaml`](../config/local_frame.yaml). Implementation and checks: [`scripts/transform_coordinates.py`](../scripts/transform_coordinates.py) (`--check`).

| Role | CRS | Notes |
|---|---|---|
| Storage of every GIS layer | **EPSG:4326** (WGS 84 lon/lat) | GeoJSON (RFC 7946) and GeoPackage |
| Projected metric CRS for GIS work | **EPSG:32644** (WGS 84 / UTM 44N) | Checked: campus longitude 78.32 E is in zone 44 (78–84 E). The campus is only 0.32° east of the zone's western edge, so at the origin the point scale factor is **1.0006** and grid convergence is **−0.80°** |
| Robot `map` frame | **Local ENU** tangent plane, origin 17.3455 N, 78.3240 E, h = 0 | Exact geodetic → ECEF → ENU on WGS 84. The code is the simulator's own `campus_geometry.geodetic_to_enu`, cross-checked against pyproj `topocentric` |

Why ENU and not UTM for ROS: in ENU, x is true east and y is true north at the origin, and distances are true ground distances (to millimetres over this campus). In UTM 44N at this location, distances are 0.06 % long (0.27 m over 450 m). More importantly, grid north is rotated 0.8° from true north, which would put a point 450 m away about 6 m sideways if the two frames were confused. `robot_localization`'s `navsat_transform` also works in a local ENU frame tied to a datum.

Measured by `transform_coordinates.py --check` over a 600 m × 600 m box around the origin:

| Check | Result |
|---|---|
| UTM zone from longitude | 44 → EPSG:32644, matches the configuration |
| Simulator ENU vs pyproj topocentric | max disagreement 1.8 × 10⁻⁹ m |
| Round trip ENU → WGS 84 → ENU | better than 10⁻⁶ m (unit test) |
| UTM vs ENU distance | max relative difference 6.0 × 10⁻⁴ |

**The origin is arbitrary**: a rounded point near the middle of the GPS fixes, not a surveyed point and not a physical feature. The provisional simulation world uses a different, equally arbitrary datum (the centroid of the user-traced KML polygon, 17.345578 N, 78.323967 E, about 3.5 m west and 8.6 m north of this origin). Neither is a control point. Once a surveyed point exists near the campus centre, both should be replaced with it.

Elevation is not modelled: the map is 2D, and NoteCam's vertical reference is undocumented.
