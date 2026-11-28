# Annotation guide: real-world ground truth for the campus YOLOv8 model

Purpose: produce **independent, human-reviewed** bounding-box labels for real VJIT images, so that train4 (and any later candidate) can be measured with `perception_validation.evaluate`. Labels must never be derived from model predictions.

## Classes: the checkpoint is the source of truth

The class list comes from `model.names` of `assets/yolo/campus_yolov8n_train4_best.pt`. It is identical to `assets/yolo/roboflow_v3_data.yaml`. Use these ids and names exactly. Do not rename, merge or add classes; anything that fits no class is left unlabelled.

| id | name | id | name | id | name |
|---|---|---|---|---|---|
| 0 | A-BLOCK | 7 | CC-ROAD | 14 | N-BLOCK |
| 1 | B-BLOCK | 8 | D-BLOCK | 15 | OBSTACLE-PERSON |
| 2 | BARRIERS | 9 | DIVIDER | 16 | OBSTACLE-VEHICLE |
| 3 | BASKETBALL-COURT | 10 | DIVIDER-2 | 17 | POSTERS |
| 4 | C-BLOCK | 11 | DIVIDER-3 | 18 | ROAD-2 |
| 5 | C-BLOCK-PATH | 12 | E-BLOCK | 19 | ROADS |
| 6 | CANTEEN | 13 | FOOTPATH | 20 | S-BLOCK |

**There are no written class definitions from 2024.** The conventions below are taken from the 2024 annotators' own ground truth, as visible in `runs/…/train4/val_batch*_labels.jpg`. Where that evidence is ambiguous it says so. Resolve open points with the original annotators (or by inspecting the Roboflow v3 export) **before** labelling a test set, and record the decision here.

## Workflow

1. Build a task: `python -m perception_validation.annotation_task --images <raw images> --names-from <frame_detections.json> --out <LOCAL task dir>`. It removes near-duplicates and creates empty label files.
2. Annotate in **CVAT** (import as "YOLO 1.1") or **Roboflow** (upload images, YOLO format). Export as YOLO: one `class cx cy w h` line per object, normalised.
3. **Second-person review** of every image: a reviewer who did not draw the boxes checks every image against this guide. Disagreements go to `uncertain.txt` (one image stem per line) with a short reason in `review_log.md`.
4. Evaluate: `python -m perception_validation.evaluate --detections <frame_detections.json> --labels <labels dir> --uncertain uncertain.txt --out quantitative/`.
5. Keep raw images and label files local unless they are free of faces and number plates. Commit only metrics and plots.

## General rules

* Tight box around the **visible** extent of the object. Do not guess hidden parts.
* **Occlusion:** label an object if at least about 25 % of it is visible and identifiable. Below that, add the image to `uncertain.txt` with "heavily occluded".
* **Truncation:** objects cut by the image border are labelled (box to the border).
* **Small objects:** label people and vehicles down to about 10 px tall. Smaller ones go to the uncertain list as "too small to judge".
* **Groups:** one box per person, per car and per motorcycle (2024 convention), never one box around a crowd or a row of bikes.
* **Reflections, posters of people, mannequins:** not OBSTACLE-PERSON.
* An image with nothing to label keeps an **empty** label file (meaning "verified empty", not "skipped").
* When unsure between two classes, do not pick one silently: add the image to the uncertain list.

## Class conventions (priority classes first)

| Class | Label | Do not label | Difficult cases |
|---|---|---|---|
| **OBSTACLE-PERSON** | Every person, standing, walking or sitting, including staff and security guards | Printed people on posters | Partly hidden behind vehicles: label if the occlusion rule allows |
| **OBSTACLE-VEHICLE** | Cars, vans, buses, motorcycles, scooters, bicycles; parked or moving; one box each | — | Rows of parked bikes: individual boxes. Bicycles were not visible in the 2024 ground truth; **confirm** that they belong here |
| **BARRIERS** | Movable barricades, traffic cones, gates and bars placed across or beside a road | Permanent walls, fences along plots | Barricades carrying signs ("Vehicles not allowed …") are BARRIERS; the sign itself is not POSTERS |
| **DIVIDER** | Black-and-yellow painted kerb along a road edge (one box per visible straight run) | — | Long curved runs: split at clear bends |
| **DIVIDER-2** | In 2024 ground truth: black-and-yellow kerbs where a road meets a paved/lawn strip | — | **Ambiguous vs. DIVIDER**: they look identical in the available examples. Resolve before labelling; until then put such kerbs in the uncertain list |
| **DIVIDER-3** | Unpainted grey stone kerbs and raised planter / lawn edges | Flat paving joints | Low edges in courtyards near benches were labelled DIVIDER-3 in 2024 |
| **ROADS** | One box over the drivable road surface in view (the 2024 convention is a large box, often the lower half of the frame) | Footpaths, lawns | Junctions: still one box per contiguous visible road surface |
| **ROAD-2**, **CC-ROAD** | Present in the class list with few examples; the meaning is **not documented** | — | **Confirm with the 2024 team** (CC-ROAD may mean a cement-concrete road). Until then: uncertain list |
| **FOOTPATH** | Paved pedestrian path beside a road or across lawns | Road surface | Stepping-stone paths across lawns: confirm whether they count (few 2024 examples) |
| A-/B-/C-/D-/E-/N-/S-BLOCK, CANTEEN | Box around the building or entrance **only when its identity is certain** (signage, a known view) | Buildings you cannot identify; the main/admin building (no class) | Identity is a site fact, not a visual one: write the evidence (sign, GPS note) in `review_log.md` |
| C-BLOCK-PATH | The covered entrance/walkway area of C-BLOCK (2024 examples show the lobby floor area) | — | Few examples: confirm |
| BASKETBALL-COURT | The court surface | — | — |
| POSTERS | Posters, banners and notice boards with printed content | Traffic signs, building name boards | — |

## Deliverables per labelled set

* `labels/<image-stem>.txt` (YOLO format), `uncertain.txt`, `review_log.md` (annotator, reviewer, date, decisions).
* Per-class object counts. Report classes with fewer than 10 test objects as "low support". Do not hide them inside overall mAP.
