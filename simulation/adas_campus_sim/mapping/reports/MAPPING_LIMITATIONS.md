# Mapping limitations (Phase 4)

Date: 2026-11-29.

## Evidence

1. **No survey data of any kind**: no RTK points, total-station measurements, tape measurements, campus plan or drone imagery.
2. **GPS evidence is weak.**
   * 15 unique phone fixes, all camera positions with no heading. Accuracy is 2–8 m where stated and unknown for 4 fixes.
   * One app reused a stale fix for different scenes. One fix carries a doubtful date.
   * The fixes come from a printed and scanned document, so no EXIF is available to confirm them.
3. **OSM covers only the outside of the campus.** The campus is a coarse outline with no internal detail. The "VJIT Ground" area conflicts with the screenshot. Several OSM tags (`building=university` on the site outline, `operator=Anurag University`) are doubtful.
4. **The Google Maps screenshot cannot be a source.** Its terms forbid derived data, it has no scale bar, a quarter of it is covered by interface elements, and it contains private account information. It stays local and visual-only.
5. **The 2024 campus video** (`VJIT Campus.mp4`, recorded in `PROJECT_AUDIT.md`) is on the unmounted NTFS drive and is not georeferenced. It was not available for this work.

## Method

6. Transcription by eye carries a risk of misreading. Every value was checked against a 400 dpi render, and OCR agreed fully on 9 records. One digit (GPS-15, 4th decimal of longitude) needed judgement; the alternative reading would move the point 10.6 m.
7. The local ENU origin is arbitrary. It differs from the provisional world's (equally arbitrary) datum by 3.5 m west and 8.6 m north. The two frames must not be mixed.
8. UTM 44N is used only for GIS work. At the campus it has a 1.0006 scale factor and a 0.8° grid convergence, so ROS uses ENU.
9. Elevation is ignored: the map is 2D.
10. The vehicle dimensions used for corridor checks are themselves provisional (the donor cart is not measured). A width check against them is only as good as those numbers.

## Tooling

11. QGIS is not installed on this machine, so no `.qgz` project is provided. The GeoPackage opens directly in QGIS 3.x. It was checked with GDAL `ogrinfo` and, in CI, with sqlite3.
12. CI does not rebuild the GeoPackage (no GDAL). It checks that the committed one matches the GeoJSON layers in layer names, feature counts, SRS and required columns. The GeoJSON layers are rebuilt and compared byte-for-byte by a unit test.
13. The OSM snapshot is fixed (retrieved 2026-11-29). Later OSM edits only appear if the snapshot is refreshed deliberately, and the inventory must then be re-reviewed.

## Scope not delivered, and why

| Brief item | Status | Reason |
|---|---|---|
| Georeferenced screenshot with control-point table and RMSE | Not done | No control points of known accuracy; licence (see GEOREFERENCING_REPORT) |
| Roads, footpaths, buildings, obstacles layers | Not created | No permitted evidence-based geometry |
| Road graph and drivable corridor | Not built | No road layer; the builder is ready and tested |
| Candidate occupancy grid, keep-out mask, Nav2 and AMCL config | Not generated | Nothing drivable |
| New Gazebo world | Not generated | The same; the provisional world is untouched |
| Mission Control map, digital twin, mapping-info panel | Not changed | Nothing new to show beyond the status |
| 12 scenarios at 0.5 m/s on the candidate map | Not run | No candidate map. None is reported as passed |
| QGIS project | Not provided | QGIS not installed; GeoPackage provided |

## Licences

* `gis/campus_boundary`, `gis/grounds`, `gis/context_roads` and `source_data/osm/` are derived from OpenStreetMap: © OpenStreetMap contributors, **ODbL 1.0**. Derived databases must stay under ODbL and carry attribution.
* `source_data/gps_control_points.csv` holds coordinates transcribed from an institutional VJIT document. The document itself stays local.
* The Google Maps screenshot is not redistributed.
