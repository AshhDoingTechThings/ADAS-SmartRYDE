#!/usr/bin/env python3
"""Safely inspect a YOLO checkpoint without training or modifying it.

Reports: path, SHA-256, file size, whether it loads, task type, class names
(read dynamically from the checkpoint, never hardcoded), training image size,
and the training-run arguments stored in the checkpoint.  Optionally runs a
single dry inference on a blank image to prove the forward pass works.

The checkpoint file is opened read-only.  Nothing is written next to it.

Usage:
    python scripts/inspect_yolo_checkpoint.py assets/yolo/campus_yolov8n_train4_best.pt \
        [--data assets/yolo/roboflow_v3_data.yaml] [--json out.json] [--dry-run]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any


def sha256(path: Path) -> str:
    """Return the SHA-256 hex digest of *path*."""
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


ROOT = Path(__file__).resolve().parents[1]


def _display(path: Path) -> str:
    """Workspace-relative path for reports (avoids machine-specific absolute paths)."""
    p = path.resolve()
    return str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else p.name


def inspect(path: Path, data_yaml: Path | None, dry_run: bool) -> dict[str, Any]:
    """Inspect the checkpoint and return a JSON-serialisable report."""
    report: dict[str, Any] = {
        "checkpoint": _display(path),
        "exists": path.exists(),
    }
    if not path.exists():
        report["loads"] = False
        report["error"] = "file not found"
        return report
    report["size_bytes"] = path.stat().st_size
    report["sha256"] = sha256(path)

    try:
        from ultralytics import YOLO  # imported lazily: optional dependency
    except Exception as exc:  # pragma: no cover - environment dependent
        report["loads"] = False
        report["error"] = f"ultralytics not importable: {exc!r}"
        return report

    try:
        model = YOLO(str(path))
    except Exception as exc:
        report["loads"] = False
        report["error"] = f"YOLO() failed: {exc!r}"
        return report

    report["loads"] = True
    report["task"] = getattr(model, "task", None)
    names = model.names  # dict[int, str] in ultralytics >= 8
    report["num_classes"] = len(names)
    report["names"] = {int(k): str(v) for k, v in dict(names).items()}
    train_args = {}
    ckpt = getattr(model, "ckpt", None) or {}
    if isinstance(ckpt, dict):
        train_args = ckpt.get("train_args", {}) or {}
        report["checkpoint_epoch"] = ckpt.get("epoch")
        report["checkpoint_date"] = ckpt.get("date")
        report["ultralytics_version_at_save"] = ckpt.get("version")
    report["train_imgsz"] = train_args.get("imgsz")
    report["train_epochs"] = train_args.get("epochs")
    report["train_base_model"] = train_args.get("model")
    # Only the file name: the stored path is a Windows path on the training PC (contains a user name).
    data_at_save = train_args.get("data")
    report["train_data_file_at_save"] = Path(str(data_at_save).replace("\\", "/")).name if data_at_save else None

    if data_yaml is not None and data_yaml.exists():
        import yaml

        data = yaml.safe_load(data_yaml.read_text())
        yaml_names = data.get("names")
        if isinstance(yaml_names, dict):
            yaml_names = [yaml_names[k] for k in sorted(yaml_names)]
        report["dataset_yaml"] = _display(data_yaml)
        report["dataset_yaml_names"] = yaml_names
        report["names_match_dataset_yaml"] = list(report["names"].values()) == list(yaml_names or [])

    if dry_run:
        import numpy as np

        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        try:
            res = model.predict(source=blank, verbose=False, conf=0.25, device="cpu")
            report["dry_run_ok"] = True
            report["dry_run_detections_on_blank"] = int(len(res[0].boxes))
        except Exception as exc:
            report["dry_run_ok"] = False
            report["dry_run_error"] = repr(exc)
    return report


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoint", type=Path)
    ap.add_argument("--data", type=Path, default=None, help="dataset YAML to cross-check class names")
    ap.add_argument("--json", type=Path, default=None, help="write report to this JSON file")
    ap.add_argument("--dry-run", action="store_true", help="run one inference on a blank image")
    args = ap.parse_args(argv)
    report = inspect(args.checkpoint, args.data, args.dry_run)
    text = json.dumps(report, indent=2, default=str)
    print(text)
    if args.json:
        args.json.write_text(text + "\n")
    return 0 if report.get("loads") else 1


if __name__ == "__main__":
    sys.exit(main())
