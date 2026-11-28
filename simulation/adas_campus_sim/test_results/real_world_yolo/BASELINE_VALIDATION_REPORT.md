# Baseline validation report: train4 on real-world VJIT images (2026-11-29)

**Model:** `assets/yolo/campus_yolov8n_train4_best.pt` (YOLOv8n, 21 classes from `model.names`, SHA-256 `4f85d97f…5358`), unchanged. No retraining, no weight changes, no vehicle actuation.

## Verdict

**Real-world validation is NOT complete.** No independent, human-reviewed ground truth exists for any real VJIT image on this machine, so **no precision, recall, F1, mAP or confusion matrix is reported** ([`quantitative/metrics.json`](quantitative/metrics.json): `NOT AVAILABLE`). The only genuine, unannotated, leakage-checked real-world material is 19 scanned photographs (17 unique) from the VJIT Green Campus document. Their results below are **qualitative**.

| Question | Answer |
|---|---|
| Independently labelled real-world images / objects | **0 / 0** |
| Real-world metrics | **NOT AVAILABLE** |
| Historical metrics (training run, own validation split; not real-world) | best epoch 49: P 0.590, R 0.644, mAP50 0.619, mAP50-95 0.483 |
| Suitable for further development? | Yes, as a starting point. Nothing here shows real-world fitness |
| Retraining justified now? | **No.** There is no labelled real-world evidence of *which* weakness to fix and no clean test set to prove a fix (see below) |

## Baseline inference on the 19 document photos

Command: `python -m perception_validation.infer --weights assets/yolo/campus_yolov8n_train4_best.pt --images <photos> --device cpu`. The images are the original crops (633–1297 px wide), letterboxed by Ultralytics to 640 px. NMS IoU is 0.7, and detections are stored from confidence 0.05 upwards. Raw outputs: [`inference/vjit_green_campus_pdf_cpu/frame_detections.json`](inference/vjit_green_campus_pdf_cpu/frame_detections.json), [`performance.csv`](inference/vjit_green_campus_pdf_cpu/performance.csv), [`summary.json`](inference/vjit_green_campus_pdf_cpu/summary.json).

| Confidence threshold | Detections | Empty images (of 19) | Per class |
|---|---|---|---|
| ≥ 0.05 | 12 | 9 | ROADS 5, A-BLOCK 2, DIVIDER-3 2, OBSTACLE-VEHICLE 1, D-BLOCK 1, OBSTACLE-PERSON 1 |
| ≥ 0.25 | 3 | 16 | ROADS 1, OBSTACLE-VEHICLE 1, D-BLOCK 1 |
| **≥ 0.40** (ROS pipeline setting) | **3** | **16** | ROADS 1, OBSTACLE-VEHICLE 1, D-BLOCK 1 |

Plots: [`plots/vjit_green_campus_pdf_cpu/confidence_distribution.png`](plots/vjit_green_campus_pdf_cpu/confidence_distribution.png), [`class_counts.png`](plots/vjit_green_campus_pdf_cpu/class_counts.png). CPU and MPS give identical class lists for every image.

### Per-image review (reviewer observations, **not ground truth**)

"Visible" lists what a human reviewer can see in the scan. It was **not** produced with an annotation tool, not double-checked and not boxed, so it must not be used as labels. Annotated outputs are kept locally in `qualitative/` (git-ignored: faces).

| Image | Visible (reviewer) | Model, conf ≥ 0.25 | Remarks |
|---|---|---|---|
| page-1 #1 (= page-7 #1) | Main building front, lawn, trees | — | The main/admin building is not one of the 21 classes |
| page-2 #1 | Tree-lined internal road, kerb, distant pedestrians | ROADS 0.44 | Plausible road detection; distant people missed |
| page-2 #2 (= page-9 #2) | D-Building garden path, palms (top-down view) | — | |
| page-2 #3 | Lawn, trees, building | — | |
| page-2 #4 | D-Building courtyard, paved path | — | |
| page-3 #1 | Security guard, barricade, "Vehicles not allowed … A-block" sign, near the canteen | — (A-BLOCK 0.21) | **Person missed** |
| page-3 #2 | Security guard, barricade, cone, kerbed road near C-BLOCK | — | **Person and barrier missed** |
| page-3 #3 | GPS caption and map thumbnail only | — | Not a scene (crop artefact) |
| page-4 #1 | Guard and barricade near C-BLOCK, banner text | — | **Person and barrier missed** |
| page-4 #2 | Building wall, NO PARKING sign, trees | — | |
| page-5 #1 | Footpath, road, kerb, **van**, a distant person | **OBSTACLE-VEHICLE 0.65** | Vehicle found. Road, footpath, kerb and the small person missed |
| page-6 #1 | Wall with anti-plastic posters and department banners | D-BLOCK 0.40 (whole frame) | `POSTERS` not predicted. Block label unverifiable |
| page-7 #2, #3 | Lawns, trees, paths | — | |
| page-8 #1 | Trees, lawn, road edge, signboard, cone | — | |
| page-8 #2 | Paved area, **gardener** watering, trees | — | **Person missed** |
| page-9 #1 | A-BLOCK courtyard, palms, paving, benches | — | |

Summary of the review: **people visible in at least 5 scans, detected in none** (the only OBSTACLE-PERSON output is 0.05, on a scan without a visible person). One vehicle, detected. Barriers visible in 3 scans, detected in none. Road visible in at least 4 scans, detected in 1.

## Latency (Apple M4, macOS; Ultralytics 8.4.220, PyTorch 2.14.1)

Two runs, 19 images each. Run 2 produced the committed `performance.csv` / `summary.json`; detections were identical in both runs.

| Device | Inference median (run 1 / run 2) | Inference p95 | Throughput |
|---|---|---|---|
| **CPU** | **42.5 / 43.1 ms** | 52.9 / 58.8 ms | **22.2 / 21.4 FPS** |
| MPS (GPU) | 73.6 / 73.7 ms | 127.5 / 80.5 ms | 15.9 / 18.8 FPS |

On MPS, torchvision's NMS has no kernel, so it ran with `PYTORCH_ENABLE_MPS_FALLBACK=1`, partly on the CPU, which makes it slower than the CPU-only run for this tiny model. These figures are for 19 still images and say nothing about the planned Jetson Orin Nano.

## Why so few detections? Evidence and limits

| Possible cause | Assessment |
|---|---|
| **Domain shift: scanned prints** | Strongest factor. The training data are 2024 colour phone photos and videos. These are near-grayscale prints (mean HSV saturation 15–20/255, against 42–70 (median 53) for the 14 dataset colour images in runs/), re-scanned, with visible scan grain. Colour cues the dataset relies on (yellow-black kerbs = DIVIDER classes, blue/ochre facades = block classes) are gone |
| Overlays and occlusion | GPS/time text boxes and map thumbnails cover part of most scans, often the lower-left corner |
| Resolution and object size | The people in the scans are small (guards and a gardener seen at a distance), and smaller still after letterboxing to 640 px. In training, the box centres cluster mid-frame (`train4/labels.jpg`) |
| Training-data imbalance | **Not** the reason for missed people: `OBSTACLE-PERSON` is the most frequent training class (≈940 instances, read from the plotted label histogram). It may explain rare classes: FOOTPATH, ROAD-2, BASKETBALL-COURT, C-BLOCK-PATH ≈10–20 instances each; **S-BLOCK ≈0** |
| Label taxonomy | Site-specific classes (A/B/C/D/E/N/S-BLOCK, CANTEEN, CC-ROAD) describe *which* building, not a generic object. They do not transfer to photos from other angles or of other buildings (e.g. the main building) |
| Confidence threshold | Lowering 0.40 → 0.05 adds only 9 detections, mostly low-confidence ROADS. Thresholding is not the main limiter here |
| Camera angle / exposure / blur | Unknown camera and height; several photos are high-key or backlit. Cannot be separated from the scan effect with this data |
| Simulator results | Unrelated: the empty Gazebo output is a different domain and says nothing about real footage, and vice versa |

**What this baseline does and does not show.** It shows the model is brittle outside its training distribution. Grayscale scans from different viewpoints largely break it, including for people, its best-represented class. It does **not** measure accuracy on real colour camera footage, which is what the vehicle will see. That needs labelled colour data (next section).

## Retraining decision

**Not recommended yet.** Requirements before any retraining experiment:

1. An independent real-world **test set with human ground truth** (≥ 300 images from ≥ 3 sessions, see `CAPTURE_PROTOCOL.md`), never used for training or tuning.
2. Baseline metrics of train4 on that test set (`perception_validation.evaluate`), with per-class AP and recall, especially OBSTACLE-PERSON, OBSTACLE-VEHICLE, BARRIERS, DIVIDER*, ROADS and FOOTPATH.
3. Only then, if specific classes are weak: a **separate** experiment (train4 untouched) with clean session-level splits, a recorded configuration, and per-class comparison on the same untouched test set. A candidate replaces train4 only if it beats it there, not because of a better training metric.

## Next steps (ranked)

1. **Get the Roboflow v3 export** (Roboflow Universe `narsing/adas-campus_cruise` v3, needs the team's account/API key). Run `perception_validation.leakage` against it, then `infer` + `evaluate` on its **67-image test split**. That yields real held-out metrics (with the same-session caveat) within an hour.
2. **Capture new colour footage** following `CAPTURE_PROTOCOL.md`, annotate it per `ANNOTATION_GUIDE.md` (`perception_validation.annotation_task` builds the CVAT/Roboflow package), and evaluate. This is the first truly independent test.
3. Optionally label the 17 document photos (task already built locally) as a small *robustness* set for degraded imagery, reported separately and not mixed with camera footage.
