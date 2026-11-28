# Real-world YOLOv8 validation (Phase 3)

Validation of the existing campus model `assets/yolo/campus_yolov8n_train4_best.pt` on genuine VJIT imagery. Offline and read-only: no retraining, no weight changes, no vehicle movement.

## Status (2026-11-29)

| Item | Result |
|---|---|
| Original camera images / raw video on this machine | **none** ([DATA_INVENTORY.md](DATA_INVENTORY.md)) |
| Independent real-world images with human ground truth | **0** |
| Real-world precision / recall / mAP | **NOT AVAILABLE** ([quantitative/metrics.json](quantitative/metrics.json)) |
| Leakage audit | Document photos **PASS** (limited); run-folder predictions, video and dashboard copies **BLOCKED**; Roboflow test split **WARNING** ([DATASET_LEAKAGE_AUDIT.md](DATASET_LEAKAGE_AUDIT.md)) |
| Qualitative baseline on 19 scanned VJIT photos | 3 detections at confidence ≥ 0.40, 16 of 19 empty; people visible in at least 5 scans, detected in none ([BASELINE_VALIDATION_REPORT.md](BASELINE_VALIDATION_REPORT.md)) |
| Inference speed (Apple M4 CPU, YOLOv8n at 640) | ≈ 43 ms median, ≈ 21–22 FPS |
| Retraining | **Not justified yet**: needs a labelled, independent test set first |
| Historical training metrics (not real-world) | mAP50 0.619, mAP50-95 0.483 (train4 own validation split, best epoch 49) |

## Documents

* [DATA_INVENTORY.md](DATA_INVENTORY.md): every source found and its category (original, already annotated, train/val/test, generated).
* [DATASET_LEAKAGE_AUDIT.md](DATASET_LEAKAGE_AUDIT.md): duplicate and leakage findings with PASS / WARNING / BLOCKED.
* [BASELINE_VALIDATION_REPORT.md](BASELINE_VALIDATION_REPORT.md): inference results, per-image review, latency, cause analysis, retraining decision, next steps.
* [ANNOTATION_GUIDE.md](ANNOTATION_GUIDE.md): how to produce independent ground truth (classes from `model.names`).
* [CAPTURE_PROTOCOL.md](CAPTURE_PROTOCOL.md): how to capture an independent real-world test set safely.

## Layout

```text
real_world_yolo/
├── inference/<set>_<device>/   frame_detections.json (raw detections, empty frames kept), performance.csv,
│                               summary.json, dashboard_perception.json (offline, not live)
├── plots/<set>_<device>/       confidence_distribution.png, class_counts.png
├── quantitative/               metrics.json (+ per_class_metrics.csv, confusion_matrix.png,
│                               precision_recall.png once ground truth exists)
├── leakage/                    leakage.json (hashes and matches), pdf_photo_crops.json (crop boxes)
└── qualitative/                annotated images - LOCAL ONLY, git-ignored (faces, number plates)
```

Raw data lives in `simulation/real_world_data/` (git-ignored), next to the historic `simulation/runs/` (git-ignored).

## Reproduce

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim && source scripts/env.sh
RAW=../real_world_data/vjit_green_campus_pdf
pdftoppm -r 213 -png $RAW/source_vjit_green_campus_7.1.5.pdf $RAW/pages/page
python3 -m perception_validation.extract_pdf_photos $RAW/pages $RAW/photos --json $RAW/photos/manifest.json
python3 -m perception_validation.leakage --runs ../runs --pdf-photos $RAW/photos \
    --video ../runs/runs/runs/detect/result/predict/output_video.mp4 --out test_results/real_world_yolo/leakage/leakage.json
python3 -m perception_validation.infer --weights assets/yolo/campus_yolov8n_train4_best.pt --images $RAW/photos \
    --out test_results/real_world_yolo/inference/vjit_green_campus_pdf_cpu \
    --annotated test_results/real_world_yolo/qualitative/vjit_green_campus_pdf_cpu --device cpu
python3 -m perception_validation.report --inference test_results/real_world_yolo/inference/vjit_green_campus_pdf_cpu/frame_detections.json \
    --plots test_results/real_world_yolo/plots/vjit_green_campus_pdf_cpu
python3 -m perception_validation.evaluate --detections test_results/real_world_yolo/inference/vjit_green_campus_pdf_cpu/frame_detections.json \
    --out test_results/real_world_yolo/quantitative [--labels <human labels> --uncertain uncertain.txt]
python3 -m pytest perception_validation/tests      # 19 unit tests, no PyTorch/ROS needed
```

For MPS, set `PYTORCH_ENABLE_MPS_FALLBACK=1` (torchvision NMS has no MPS kernel).
