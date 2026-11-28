"""Baseline inference of the EXISTING checkpoint on genuine, unannotated images or video.

    python -m perception_validation.infer --weights assets/yolo/campus_yolov8n_train4_best.pt \
        --images <dir> [--video <file> --video-stride 5] --out <inference_dir> \
        [--annotated <local_dir>] [--device cpu|mps|cuda:0] [--imgsz 640] [--conf 0.05]

Writes ``frame_detections.json`` (every detection with confidence, pixel and normalised boxes,
frame id, timestamp and per-frame latency; empty frames are kept and flagged) and
``performance.csv``. Annotated images are optional and should go to a LOCAL, git-ignored
directory because real campus images can show faces and number plates.

Preprocessing is Ultralytics' own: letterbox to ``imgsz`` (stride 32), BGR->RGB, /255.
Source files are only read, never modified. The checkpoint is opened read-only.
"""
from __future__ import annotations

import argparse
import csv
import os
import platform
import time
from pathlib import Path
from typing import Any

from .detections import FrameResult, detections_from_arrays, frames_to_json, normalize_names, summarize
from .hashing import sha256_file

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
SUMMARY_THRESHOLDS = (0.05, 0.25, 0.40)     # 0.40 = confidence_threshold of the ROS yolo_detector


def environment(device: str, weights: Path, model: Any, imgsz: int, conf: float) -> dict[str, Any]:
    import torch
    import ultralytics
    return {
        "weights": str(weights), "weights_sha256": sha256_file(weights), "task": getattr(model, "task", None),
        "class_names": normalize_names(model.names), "device": device, "imgsz": imgsz, "conf_floor": conf,
        "iou": 0.7, "preprocessing": f"Ultralytics letterbox to {imgsz} px (stride 32), BGR->RGB, scale 1/255; "
                                       "boxes mapped back to original-image pixels",
        "ultralytics": ultralytics.__version__, "torch": torch.__version__, "python": platform.python_version(),
        "machine": f"{platform.system()} {platform.machine()} ({platform.processor() or 'n/a'})",
        # torchvision NMS has no MPS kernel: with this set, NMS runs on the CPU inside the MPS timing
        "pytorch_enable_mps_fallback": os.environ.get("PYTORCH_ENABLE_MPS_FALLBACK"),
    }


def _run(model: Any, image: Any, device: str, imgsz: int, conf: float) -> tuple[Any, float]:
    t0 = time.perf_counter()
    res = model.predict(image, device=device, imgsz=imgsz, conf=conf, iou=0.7, verbose=False)[0]
    return res, (time.perf_counter() - t0) * 1000.0


def _frame(res: Any, names: dict[int, str], source: str, frame_id: int, ts: float | None,
           wall_ms: float) -> FrameResult:
    h, w = res.orig_shape
    b = res.boxes
    dets = detections_from_arrays(b.xyxy.cpu().numpy(), b.conf.cpu().numpy(), b.cls.cpu().numpy(), names, w, h)
    speed = {k: round(float(v), 2) for k, v in (res.speed or {}).items()}
    speed["wall"] = round(wall_ms, 2)
    return FrameResult(source, frame_id, ts, int(w), int(h), dets, speed)


def run(weights: Path, images: Path | None, video: Path | None, out: Path, annotated: Path | None,
        device: str, imgsz: int, conf: float, video_stride: int) -> list[FrameResult]:
    import cv2
    from ultralytics import YOLO

    model = YOLO(str(weights))
    names = normalize_names(model.names)
    import numpy as np
    model.predict(np.zeros((imgsz, imgsz, 3), np.uint8), device=device, imgsz=imgsz, verbose=False)  # warm-up, untimed
    frames: list[FrameResult] = []
    if annotated:
        annotated.mkdir(parents=True, exist_ok=True)
    if images:
        for i, f in enumerate(sorted(p for p in images.iterdir() if p.suffix.lower() in IMAGE_EXT)):
            img = cv2.imread(str(f))                                         # original file, unmodified
            res, wall = _run(model, img, device, imgsz, conf)
            frames.append(_frame(res, names, f.name, i, None, wall))
            if annotated:
                cv2.imwrite(str(annotated / f"{f.stem}_pred.jpg"), res.plot(conf=True, line_width=2))
    if video:
        cap = cv2.VideoCapture(str(video))
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        writer = None
        idx = 0
        while True:
            ok, img = cap.read()
            if not ok:
                break
            if idx % video_stride == 0:
                res, wall = _run(model, img, device, imgsz, conf)
                frames.append(_frame(res, names, video.name, idx, round(idx / fps, 3), wall))
                if annotated:
                    plot = res.plot(conf=True, line_width=2)
                    if writer is None:
                        h, w = plot.shape[:2]
                        writer = cv2.VideoWriter(str(annotated / f"{video.stem}_pred.mp4"),
                                                 cv2.VideoWriter_fourcc(*"mp4v"), fps / video_stride, (w, h))
                    writer.write(plot)
            idx += 1
        if writer is not None:
            writer.release()
    out.mkdir(parents=True, exist_ok=True)
    meta = environment(device, weights, model, imgsz, conf)
    meta["summary"] = summarize(frames, SUMMARY_THRESHOLDS)
    (out / "frame_detections.json").write_text(frames_to_json(frames, meta))
    with (out / "performance.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["source", "frame_id", "timestamp_s", "width", "height", "detections_ge_0.25", "empty_ge_0.25",
                    "preprocess_ms", "inference_ms", "postprocess_ms", "wall_ms"])
        for fr in frames:
            n = sum(1 for d in fr.detections if d.confidence >= 0.25)
            w.writerow([fr.source, fr.frame_id, fr.timestamp_s, fr.width, fr.height, n, n == 0,
                        fr.speed_ms.get("preprocess"), fr.speed_ms.get("inference"), fr.speed_ms.get("postprocess"),
                        fr.speed_ms.get("wall")])
    return frames


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", type=Path, required=True)
    ap.add_argument("--images", type=Path)
    ap.add_argument("--video", type=Path)
    ap.add_argument("--video-stride", type=int, default=1)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--annotated", type=Path, help="LOCAL directory for annotated outputs (may contain faces)")
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.05, help="floor for stored detections; summaries apply 0.25/0.40")
    a = ap.parse_args()
    if not a.images and not a.video:
        ap.error("give --images and/or --video")
    frames = run(a.weights, a.images, a.video, a.out, a.annotated, a.device, a.imgsz, a.conf, a.video_stride)
    print(f"{len(frames)} frames -> {a.out / 'frame_detections.json'}")


if __name__ == "__main__":
    main()
