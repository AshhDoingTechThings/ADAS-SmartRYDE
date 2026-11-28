"""Turn inference + evaluation outputs into report artefacts.

    python -m perception_validation.report --inference <frame_detections.json> --out <real_world_yolo dir>

Writes (all derived from genuine model output; no imagery, so safe to commit):
  inference/summary.json              class counts per threshold, empty frames, latency, FPS
  inference/dashboard_perception.json fields matching Mission Control's /perception/status view
  qualitative/../plots/*.png          confidence distribution and class-count plots
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

from .detections import frames_from_json, summarize, temporal_consistency

THRESHOLDS = (0.05, 0.25, 0.40)


def dashboard_payload(meta: dict[str, Any], frames: list[Any], threshold: float = 0.40) -> dict[str, Any]:
    """Shape matches the dashboard's PerceptionState so the Perception page can display it later.
    It is labelled as offline real-world validation, never as live simulator data."""
    last = frames[-1] if frames else None
    names = meta["class_names"]
    return {
        "source": "offline_real_world_validation",
        "live": False,
        "available": True,
        "reason": "",
        "model_name": Path(meta["weights"]).name,
        "weights_sha256": meta["weights_sha256"],
        "task": meta.get("task"),
        "num_classes": len(names),
        "class_names": [names[k] for k in sorted(names, key=int)],
        "frames_processed": len(frames),
        "last_inference_ms": last.speed_ms.get("inference") if last else None,
        "last_successful_inference": last.source if last else None,
        "confidence_threshold": threshold,
        "device": meta["device"],
        "camera": "not a live camera: offline images (see DATA_INVENTORY.md)",
        "frames": [{"source": f.source, "frame_id": f.frame_id,
                    "detections": [{"class_name": d.class_name, "score": d.confidence,
                                    "bbox_xyxy": list(d.bbox_xyxy)} for d in f.detections if d.confidence >= threshold],
                    "inference_ms": f.speed_ms.get("inference")} for f in frames],
    }


def plots(frames: list[Any], out: Path, title: str) -> list[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(parents=True, exist_ok=True)
    confs = [d.confidence for f in frames for d in f.detections]
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.hist(confs, bins=[i / 20 for i in range(21)], color="#4c8dff", edgecolor="#1a1f28")
    for t, c in ((0.25, "#f0a534"), (0.40, "#ef4b4b")):
        ax.axvline(t, color=c, ls="--", lw=1, label=f"threshold {t:.2f}")
    ax.set_xlabel("confidence")
    ax.set_ylabel("detections")
    ax.set_title(f"{title}: confidence of all detections >= 0.05 (n={len(confs)}, frames={len(frames)})", fontsize=9)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "confidence_distribution.png", dpi=120)
    plt.close(fig)
    s = summarize(frames, THRESHOLDS)
    fig, ax = plt.subplots(figsize=(7, 4))
    classes = list(s["by_threshold"]["0.05"]["per_class"])
    for k, (t, col) in enumerate((("0.05", "#9aa3b2"), ("0.25", "#4c8dff"), ("0.40", "#2fbf71"))):
        counts = [s["by_threshold"][t]["per_class"].get(c, 0) for c in classes]
        ax.bar([i + (k - 1) * 0.27 for i in range(len(classes))], counts, width=0.27, label=f"conf >= {t}", color=col)
    ax.set_xticks(range(len(classes)), classes, rotation=30, ha="right", fontsize=8)
    ax.set_ylabel("detections")
    ax.set_title(f"{title}: detections per class", fontsize=9)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "class_counts.png", dpi=120)
    plt.close(fig)
    return ["confidence_distribution.png", "class_counts.png"]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inference", type=Path, required=True)
    ap.add_argument("--plots", type=Path, required=True)
    ap.add_argument("--title", default="baseline")
    a = ap.parse_args()
    meta, frames = frames_from_json(a.inference.read_text())
    summary = summarize(frames, THRESHOLDS)
    summary["temporal_consistency@0.40"] = temporal_consistency(frames, 0.40)
    summary["generated"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    d = a.inference.parent
    (d / "summary.json").write_text(json.dumps(summary, indent=1, allow_nan=False))
    (d / "dashboard_perception.json").write_text(json.dumps(dashboard_payload(meta, frames), indent=1, allow_nan=False))
    print("plots:", plots(frames, a.plots, a.title))


if __name__ == "__main__":
    main()
