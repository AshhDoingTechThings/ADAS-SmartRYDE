# Data inventory: real-world perception validation (audit of 2026-11-29)

Everything that could serve as real-world VJIT data was searched for: the home folder (including Downloads), the earlier backup folder `~/ADAS-Campus_Cruise-Sim`, `simulation/runs/` including `runs.zip`, a Spotlight search for the dataset and capture file names, and all mounted volumes. **The historic project drive (read-only NTFS) was not mounted**, so it could not be checked.

## Categories

| # | Category | Found |
|---|---|---|
| 1 | Original camera images (unmodified files from the camera) | **none** |
| 2 | Original video (unmodified) | **none** |
| 3 | Images already annotated by the old model | 14 images + 1 video in `runs/…/result/predict/` (and their 14 copies in the dashboard's Campus Reference) |
| 4 | Training images | only visible inside plotted batch mosaics (`train_batch*.jpg`, boxes drawn) |
| 5 | Validation images | 48 of 172 visible inside `val_batch0-2_labels.jpg` (ground-truth boxes drawn) |
| 6 | Test images | **none** (the Roboflow export with the 67-image test split is not on this machine) |
| 7 | Other generated outputs | training curves, confusion matrices, `val_batch*_pred.jpg` |
| — | **New:** scanned institutional photographs | 19 photos from the *VJIT Green Campus Initiatives* document (17 unique), provided on 2026-11-29 |

## `simulation/runs/` (local only, git-ignored, 480 MB)

| Path | What it is | Category |
|---|---|---|
| `runs.zip` (214 MB) | Archive of `runs/runs/` (same 64-entry file list) | duplicate |
| `detect/train/` | 2-epoch run, mAP50 0.040, `best.pt` = `last.pt` | aborted run |
| `detect/train2/` | No weights saved | aborted run |
| `detect/train3/` | 50 epochs, dataset v1 (22 classes), best mAP50 0.528. `best.pt` SHA-256 `91544b51…99f6` = `assets/yolo/campus_yolov8n_train3_best.pt` | superseded model |
| `runs/runs/detect/train4/` | 50 epochs, dataset v3 (21 classes), best epoch 49: P 0.590, R 0.644, mAP50 0.619, mAP50-95 0.483. `best.pt` SHA-256 `4f85d97f…5358` = `assets/yolo/campus_yolov8n_train4_best.pt` (the checkpoint used everywhere) | model in use |
| `train4/train_batch0-2.jpg` | Mosaic-augmented training batches with ground-truth boxes | 4, generated |
| `train4/train_batch1360-1362.jpg` | Late-epoch training batches (mosaic off), ground-truth boxes, 48 images | 4, generated |
| `train4/val_batch0-2_labels.jpg` | 48 validation images with ground-truth boxes and file-name headers | 5, generated |
| `train4/val_batch0-2_pred.jpg` | Same 48 images with train4 predictions | 7 |
| `runs/runs/detect/result/predict/*.jpg` | 13 images named `<capture>_jpg.rf.<hash>.jpg` (Roboflow export naming, 640×640) plus `predict3.jpg` (640×640, source unrecorded), all with old-model boxes drawn in. Captured 12 Nov 2024 (`20241112_*`, `VID_20241112_*` frames) | 3 |
| `runs/runs/detect/result/predict/output_video.mp4` | 24.17 s, 701 frames, 29 fps, 1080×1920 portrait. Re-encoded by FFmpeg/OpenCV (`Lavf58.76.100`), boxes burned in, no GPS or creation metadata. A walk along a tree-lined road past A-BLOCK | 3 |
| `ADAS.PY`, `path.py`, `pathline.py` | 2024 webcam demos using train3 (box drawing, road-centre steering idea) | code |
| `Question Bank-Data Structures.docx` | Unrelated document | unrelated |

No original photo, raw video frame, label file or dataset split exists in this folder.

## Roboflow dataset (not available locally)

`assets/yolo/roboflow_v3_data.yaml` names the source: Roboflow Universe `narsing/adas-campus_cruise` version 3, CC BY 4.0, https://universe.roboflow.com/narsing/adas-campus_cruise/dataset/3. `PROJECT_AUDIT.md` (2026-11-27) recorded the export `ADAS campus_cruise.v3i.yolov8.zip` with **622 train / 172 valid / 67 test** images; it is no longer in Downloads. Downloading it needs a Roboflow account/API key. Its **test split is the only human-labelled real-world data known to exist** (see the leakage audit for its limits).

## VJIT Green Campus Initiatives document (new, local copy only)

* Source: 9-page scanned PDF supplied by the user (`XHuC06-7.1.5(3).pdf`, institutional report signed by the Principal). Copy kept at `simulation/real_world_data/vjit_green_campus_pdf/` (git-ignored).
* Pages rendered at 213 dpi (the scan's native resolution), photos cropped with `perception_validation.extract_pdf_photos`. Crop boxes: [`leakage/pdf_photo_crops.json`](leakage/pdf_photo_crops.json).
* **19 photographs, 17 unique.** Page 7 #1 repeats page 1 #1, and page 9 #2 repeats page 2 #2 (pHash distance 2 and 4). A blank placeholder frame on page 5 was skipped.
  * *Correction (Phase 4 GPS audit, 2026-11-29):* `page-3_photo2` and `page-3_photo3` are two crops of **one** photograph, split by the extractor at a burned-in caption. So the crops hold 18 photographs, 16 unique. `page-4_photo1` shows the same scene and GPS fix as that photograph, with a different crop and caption. The page 5 "blank" frame has a GPS overlay printed below the empty image area. Detection results above are per crop and remain as reported. See `mapping/reports/GPS_CONTROL_POINT_AUDIT.md`.
* Capture information burned into the photos: GPS Map Camera, 30 Aug 2023 and 30 Sep 2023; NoteCam, 28 Feb 2024. Locations include the canteen near A-BLOCK, near C-BLOCK, the Engineering Labs, D-Building, the main building and lawns.
* Nature: genuine VJIT photographs that were **not** produced or annotated by the model. They are **reproductions**, though: printed, scanned, almost grayscale (mean HSV saturation 15–20 of 255 per crop), with GPS/time text boxes and map thumbnails burned in, and some crops include a caption line or part of the signature stamp. Camera, lens and mounting height are unknown.
* Content: buildings, roads, footpaths, lawns, trees, security staff, a gardener, a van, barricades, no-parking signs and posters.

## Other material

* `dashboard/frontend/public/campus-reference/`: re-encoded copies of the 14 annotated prediction images plus two train4 plots (category 3, published in the public repository earlier with the user's consent; some show identifiable students).
* Google Maps satellite screenshot (supplied 2026-11-29): not perception data. It is useful for future map work, together with the GPS coordinates printed on the document's photos.
