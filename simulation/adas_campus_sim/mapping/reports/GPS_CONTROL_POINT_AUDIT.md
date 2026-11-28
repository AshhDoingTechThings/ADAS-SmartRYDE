# GPS control point audit (Phase 4, step 1)

Date: 2026-11-29. Data: [`source_data/gps_control_points.csv`](../source_data/gps_control_points.csv). Machine-readable results: [`gps_audit.json`](gps_audit.json). Figure: [`figures/gps_control_points.png`](figures/gps_control_points.png).

## Summary

* The only geodetic evidence for the real campus is **19 GPS text overlays** burned into photographs in the scanned *VJIT Green Campus Initiatives* document (9 pages). They reduce to **15 unique position fixes**.
* **Every one is a camera position from a phone** (`CAMERA_CAPTURE_POSITION`). None marks an identifiable feature such as a road centre, a kerb or a building corner. No compass heading is printed, so the direction the camera faced is unknown.
* Stated horizontal accuracy (NoteCam only): 2.1 to 8.2 m for 9 fixes, 20.1 m and 71.3 m for two more. The four GPS Map Camera fixes print no accuracy at all.
* **No point qualifies as a verified control point.** The set can locate the campus to within a few tens of metres and show which part was photographed. It cannot georeference an image or define road geometry (see [GEOREFERENCING_REPORT.md](GEOREFERENCING_REPORT.md)).

## Sources and method

| Item | Detail |
|---|---|
| Source | `source_vjit_green_campus_7.1.5.pdf`, an institutional report supplied by the user. Kept locally in `simulation/real_world_data/vjit_green_campus_pdf/` (git-ignored, not published) |
| Renders | 213 dpi (native scan) and 400 dpi page renders, made with `pdftoppm` (local only) |
| Apps | **NoteCam** (28 Feb 2024): latitude, longitude, elevation ± uncertainty, *Accuracy*, time, free-text note. **GPS Map Camera** (30 Aug 2023, one 30 Sep 2023): latitude, longitude, time with zone, and an address line reverse-geocoded by the app |
| Transcription | Every digit was read **by eye** from the overlays, using the 400 dpi renders wherever a crop was ambiguous. Values are stored exactly as printed (`printed_latitude` / `printed_longitude`). The validator rejects any rounding or padding |
| Independent check | Tesseract OCR re-read the crops. OCR is a check, never the source |
| Unclear values | None. Every coordinate was legible. The rule was to write `UNKNOWN` for an unclear coordinate, and the validator supports it |

**Corrections to the Phase 3 photo extraction found here:**
* `page-3_photo2` and `page-3_photo3` are **one photograph**. The extractor split it at the burned-in caption "No Parking Zone near C-block". This is GPS-07.
* The skipped "blank placeholder" on page 5 has a GPS overlay printed below an empty image area. This is GPS-11.

## Unique position fixes

Local ENU frame: origin 17.3455 N, 78.3240 E (arbitrary, not surveyed). x is metres east, y is metres north.

| Fix | Records | Date, time | Lat, lon (as printed) | ENU x, y [m] | Stated accuracy | App note / address | What the photo shows |
|---|---|---|---|---|---|---|---|
| GPS-01 | 01, 13 | 2024-02-28 09:57 | 17.345658, 78.323985 | −1.6, 17.5 | 4.6 m | "VJIT" | Main building facade across the lawn |
| GPS-02 | 02 | 09:56 | 17.345849, 78.324131 | 13.9, 38.6 | 5.4 m | "VJIT" | Tree-lined internal road with painted kerb |
| GPS-03 | 03, 19 | 09:52 | 17.346633, 78.32353 | −50.0, 125.4 | 3.0 m | "D-Building" | Palms and lattice path seen from above |
| GPS-04 | 04 | 09:58 | 17.345672, 78.323927 | −7.8, 19.0 | 2.1 m | "VJIT" | Lawn, trees, paved strip |
| GPS-05 | 05 | 09:54 | 17.346655, 78.323729 | −28.8, 127.8 | **71.3 m** | "D-Building" | Stepping-stone garden path |
| GPS-06 | 06 | 2023-08-30 12:28 | 17.346443, 78.323915 | −9.0, 104.4 | none | "VJIT CANTEEN" (reverse geocode) | Barricade in a corridor between buildings |
| GPS-07 | 07, 08, 12 | 2023-08-30 11:40 | 17.344216, 78.324033 | 3.5, −142.1 | none | "ENGINEERING LABS"; captions "…near C-block" | Guard and barricade on a road; also posters on a wall (stale fix) |
| GPS-09 | 09 | **2023-09-30** 11:39 | 17.344147, 78.324056 | 6.0, −149.7 | none | "ENGINEERING LABS" | Wall with NO PARKING sign |
| GPS-10 | 10 | 2023-08-30 11:40 | 17.344199, 78.324034 | 3.6, −144.0 | none | "ENGINEERING LABS" | Footpath beside a tree-lined road, van |
| GPS-11 | 11 | 2023-08-30 11:44 | 17.344384, 78.324002 | 0.2, −123.5 | none | "ENGINEERING LABS" | Image blank in the scan |
| GPS-14 | 14 | 2024-02-28 09:57 | 17.345669, 78.323959 | −4.4, 18.7 | 8.2 m | "VJIT" | Lawn and paved strip |
| GPS-15 | 15 | 09:57 | 17.345673, 78.323944 | −6.0, 19.2 | 2.2 m | "VJIT" | Lawn and paved strip |
| GPS-16 | 16 | 09:57 | 17.345756, 78.324101 | 10.7, 28.3 | 3.0 m | "VJIT" | Road edge with raised kerb, lawn |
| GPS-17 | 17 | 10:29 | 17.345867, 78.323909 | −9.7, 40.6 | 5.0 m | "VJIT Campus Watering" | Gardener in a paved courtyard |
| GPS-18 | 18 | 10:04 | 17.344402, 78.323865 | −14.4, −121.5 | 20.1 m | "VJIT A-Block" | Courtyard with planters |

Spread of the 15 fixes: **64 m east–west by 278 m north–south**, with GPS-03 and GPS-09 farthest apart (281 m).

## Integrity checks

| Check | Result |
|---|---|
| Schema: required columns first, in the specified order; extra columns documented | PASS |
| Values equal the printed text exactly | PASS (19/19) |
| Plausibility window (17.0–17.8 N, 78.0–78.8 E) | PASS (19/19) |
| Duplicate records point to an existing primary with identical coordinates | PASS. GPS-13 = GPS-01 and GPS-19 = GPS-03 (same photographs reprinted, pHash distance 2 and 4 in the Phase 3 audit) |
| Fix groups hold a single coordinate | PASS. 15 groups |
| Confidence consistent with stated accuracy (> 10 m or none → LOW) | PASS |
| `coordinate_type` other than camera position only with an independent position check | PASS (none claimed) |
| Inside the OSM site outline (way 75444902) | 15/15 inside, 9.4 to 56.6 m from its edge. This shows consistency only, because the outline itself is unverified |
| Walking-speed plausibility of consecutive fixes in the same session | PASS. The fastest step is GPS-05 → GPS-02: 98.9 m in about 2 minutes (0.8 m/s; at least 0.55 m/s allowing for minute rounding). Every other step is slower |
| OCR cross-check of the transcription | 9 agree, 5 partial (one coordinate read and matching, the other not found or misread), 2 not read, 1 no image (GPS-11 is on the page render only), **2 disagree** (below) |

**OCR disagreements, resolved by a second visual check:**
* GPS-14: OCR returned "78.22395", an obvious misread (dropped and changed digits). The 400 dpi overlay reads 78.323959.
* GPS-15: OCR returned 78.323844. The 400 dpi overlay reads 78.323944; the fourth decimal has the same glyph as the 9 in "579.76". The transcription is kept and the note in the CSV records that a misread would move the point 10.6 m west. This is the only digit in the set that needed a judgement call.

## Findings that limit the use of these points

1. **Camera positions, not features.** The phone was somewhere near the photographer. Even with a perfect fix, the photographed object (a building, the road centre) is an unknown distance away in an unknown direction.
2. **A stale fix in GPS Map Camera.** GPS-07, GPS-08 and GPS-12 carry identical coordinates to the microdegree and the same minute, but show two different scenes: a road barricade, and posters on a wall that is probably indoors. The app did not update its position between shots. Its other fixes cannot be trusted to better than tens of metres.
3. **No accuracy for the GPS Map Camera set.** Its address lines ("VJIT CANTEEN", "ENGINEERING LABS") come from the app's reverse geocoder, the nearest named map place. They are not evidence of where the photographer stood.
4. **A date anomaly.** GPS-09 is dated 30/09/23, one month after the rest of the series, yet stamped one minute earlier in the day and 8 m away. It is recorded as printed; the date may be wrong.
5. **Coarse fixes.** GPS-05 (71.3 m) and GPS-18 (20.1 m) are too coarse even for checking.
6. **Two independent sessions, no common point.** The 2023 and 2024 sessions never photographed the same identifiable spot, so a bias between them cannot be measured.
7. **Ellipsoid versus geoid.** NoteCam elevations (578–582 m) are not used. Their vertical reference is undocumented, and the map is 2D.
8. **The scans are reproductions.** The coordinates survive printing and scanning as text, but no EXIF metadata is available to confirm them.

## Usable as

* Coarse location of the campus and of the photographed areas, in WGS 84.
* A consistency check against other sources: OSM, a future survey, a georeferenced plan.
* Labels for where existing photographs were taken.

## Not usable as

* Ground control points for georeferencing (no identifiable features, accuracy unknown or several metres).
* Road, kerb or building positions.
* Navigation waypoints.

## What would turn this into real control

At least 6 points at **identifiable, permanent features**, such as kerb corners at junctions, gate posts and building corners, spread across the campus. Measure each with RTK GNSS (better than 5 cm), or failing that with a phone GNSS averaged for 2–3 minutes per point, logging the accuracy. Record a photo of each point with the antenna on the feature. The template is `source_data/gps_control_points.csv` with `coordinate_type` = `VERIFIED_LANDMARK` / `ROAD_REFERENCE` / `BUILDING_REFERENCE` and `verification_status` ending in `_POSITION_VERIFIED`.

## Reproduce

```bash
cd simulation/adas_campus_sim && source scripts/env.sh
python3 -m mapping.scripts.extract_gps_evidence                     # validation, spread, figure
python3 -m mapping.scripts.extract_gps_evidence --ocr ../real_world_data/vjit_green_campus_pdf/photos   # + OCR (needs local raw crops)
python3 -m pytest mapping/tests
```
