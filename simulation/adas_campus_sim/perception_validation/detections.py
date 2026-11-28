"""Detection records, class mapping, confidence filtering and JSON serialization.

Pure Python + numpy (no PyTorch / Ultralytics), so the logic is unit-testable anywhere.
Class names always come from the checkpoint (``model.names``); an unknown class id is an
error, never silently relabelled.
"""
from __future__ import annotations

import json
import math
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field
from typing import Any


@dataclass(frozen=True)
class Detection:
    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]     # pixels in the ORIGINAL image
    bbox_xywhn: tuple[float, float, float, float]    # normalised centre-x, centre-y, width, height


@dataclass
class FrameResult:
    source: str
    frame_id: int
    timestamp_s: float | None
    width: int
    height: int
    detections: list[Detection] = field(default_factory=list)
    speed_ms: dict[str, float] = field(default_factory=dict)   # preprocess / inference / postprocess / wall

    @property
    def empty(self) -> bool:
        return not self.detections


def normalize_names(names: Mapping[int, str] | Sequence[str]) -> dict[int, str]:
    """Checkpoint names as {id: name}. Accepts Ultralytics' dict or a list; ids must be 0..n-1."""
    mapping = dict(enumerate(names)) if isinstance(names, (list, tuple)) else {int(k): str(v) for k, v in names.items()}
    if sorted(mapping) != list(range(len(mapping))):
        raise ValueError(f"class ids must be contiguous 0..n-1, got {sorted(mapping)}")
    return mapping


def detections_from_arrays(xyxy: Iterable[Sequence[float]], conf: Iterable[float], cls: Iterable[float],
                           names: Mapping[int, str], width: int, height: int,
                           min_confidence: float = 0.0) -> list[Detection]:
    """Build Detection records from raw model outputs (already in original-image pixels)."""
    if width <= 0 or height <= 0:
        raise ValueError("image width/height must be positive")
    out = []
    for box, c, k in zip(xyxy, conf, cls, strict=True):
        cid, score = int(k), float(c)
        if cid not in names:
            raise KeyError(f"class id {cid} is not in the checkpoint's model.names")
        if not math.isfinite(score) or not 0.0 <= score <= 1.0:
            raise ValueError(f"confidence must be a finite value in [0, 1], got {c!r}")
        if score < min_confidence:
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        x1, x2 = max(0.0, min(x1, x2)), min(float(width), max(x1, x2))
        y1, y2 = max(0.0, min(y1, y2)), min(float(height), max(y1, y2))
        out.append(Detection(cid, names[cid], round(score, 4), (round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)),
                             (round((x1 + x2) / 2 / width, 5), round((y1 + y2) / 2 / height, 5),
                              round((x2 - x1) / width, 5), round((y2 - y1) / height, 5))))
    return sorted(out, key=lambda d: -d.confidence)


def filter_confidence(dets: Iterable[Detection], threshold: float) -> list[Detection]:
    """Keep detections with confidence >= threshold (inclusive, like Ultralytics' ``conf``)."""
    return [d for d in dets if d.confidence >= threshold]


def summarize(frames: Sequence[FrameResult], thresholds: Sequence[float]) -> dict[str, Any]:
    """Counts per class at each confidence threshold, empty-frame counts and latency statistics."""
    summary: dict[str, Any] = {"frames": len(frames), "by_threshold": {}}
    for t in thresholds:
        kept = [filter_confidence(f.detections, t) for f in frames]
        counts = Counter(d.class_name for ds in kept for d in ds)
        summary["by_threshold"][f"{t:.2f}"] = {
            "detections": sum(len(ds) for ds in kept),
            "empty_frames": sum(1 for ds in kept if not ds),
            "per_class": dict(sorted(counts.items(), key=lambda kv: -kv[1])),
        }
    for key in ("inference", "wall"):
        vals = sorted(f.speed_ms[key] for f in frames if key in f.speed_ms)
        if vals:
            summary[f"{key}_ms"] = {"median": round(_percentile(vals, 50), 2), "p95": round(_percentile(vals, 95), 2),
                                    "mean": round(sum(vals) / len(vals), 2), "n": len(vals)}
    if "wall_ms" in summary and summary["wall_ms"]["mean"] > 0:
        summary["throughput_fps"] = round(1000.0 / summary["wall_ms"]["mean"], 2)
    return summary


def _percentile(sorted_vals: Sequence[float], q: float) -> float:
    if not sorted_vals:
        raise ValueError("no values")
    pos = (len(sorted_vals) - 1) * q / 100.0
    lo, hi = math.floor(pos), math.ceil(pos)
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (pos - lo)


def frames_to_json(frames: Sequence[FrameResult], meta: Mapping[str, Any]) -> str:
    """Serialize to strict JSON (NaN/Infinity are rejected rather than written)."""
    payload = {"meta": dict(meta),
               "frames": [{**asdict(f), "empty": f.empty} for f in frames]}
    return json.dumps(payload, indent=1, allow_nan=False)


def frames_from_json(text: str) -> tuple[dict[str, Any], list[FrameResult]]:
    data = json.loads(text)
    frames = []
    for f in data["frames"]:
        dets = [Detection(d["class_id"], d["class_name"], d["confidence"], tuple(d["bbox_xyxy"]),
                          tuple(d["bbox_xywhn"])) for d in f["detections"]]
        frames.append(FrameResult(f["source"], f["frame_id"], f["timestamp_s"], f["width"], f["height"], dets,
                                  f["speed_ms"]))
    return data["meta"], frames


def temporal_consistency(frames: Sequence[FrameResult], threshold: float) -> dict[str, dict[str, float | int]]:
    """Per class: how often a class detected in frame t (>= threshold) is detected again in frame t+1.

    A frame-to-frame persistence measure of the DETECTOR on consecutive processed frames. It is
    not object tracking (no identities are associated) and says nothing about correctness.
    """
    present = [{d.class_name for d in f.detections if d.confidence >= threshold} for f in frames]
    out: dict[str, dict[str, float | int]] = {}
    for name in sorted(set().union(*present)) if present else []:
        frames_with = sum(1 for p in present if name in p)
        pairs = sum(1 for a in present[:-1] if name in a)
        kept = sum(1 for a, b in zip(present, present[1:], strict=False) if name in a and name in b)
        out[name] = {"frames_with_class": frames_with, "persistence": round(kept / pairs, 4) if pairs else 0.0}
    return out
