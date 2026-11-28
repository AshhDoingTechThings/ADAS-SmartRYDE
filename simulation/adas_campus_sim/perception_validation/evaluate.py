"""Detection metrics against INDEPENDENT, human-reviewed ground truth (YOLO-format labels).

    python -m perception_validation.evaluate --detections <frame_detections.json> \
        --labels <dir of <image-stem>.txt> --out <quantitative_dir> [--uncertain <list.txt>]

    # no ground truth yet: writes metrics.json with status "NOT AVAILABLE" and nothing else
    python -m perception_validation.evaluate --detections <...> --out <dir>

Label files: one ``class cx cy w h`` line per object (normalised), class ids from the
checkpoint's ``model.names``; an empty file means "verified: nothing to label". Images listed
in ``--uncertain`` are excluded and reported separately. Model predictions must never be used
as labels.

Metrics (per class and overall): support, TP/FP/FN, precision, recall and F1 at the reporting
thresholds (0.25 and the ROS pipeline's 0.40), AP50 and AP50-95 (COCO 101-point
interpolation, IoU 0.50:0.05:0.95), a confusion matrix with a background row/column
(IoU 0.45, conf 0.25), PR curves and the confidence distribution of TPs and FPs.
"""
from __future__ import annotations

import argparse
import csv
import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .detections import FrameResult, frames_from_json, normalize_names

IOU_THRESHOLDS = np.round(np.arange(0.50, 0.96, 0.05), 2)
REPORT_CONF = (0.25, 0.40)
CM_IOU, CM_CONF = 0.45, 0.25


@dataclass(frozen=True)
class Box:
    cls: int
    cx: float
    cy: float
    w: float
    h: float
    conf: float = 1.0

    def xyxy(self) -> np.ndarray:
        return np.array([self.cx - self.w / 2, self.cy - self.h / 2, self.cx + self.w / 2, self.cy + self.h / 2])


def iou_matrix(a: Sequence[Box], b: Sequence[Box]) -> np.ndarray:
    if not a or not b:
        return np.zeros((len(a), len(b)))
    A = np.stack([x.xyxy() for x in a])[:, None, :]
    B = np.stack([x.xyxy() for x in b])[None, :, :]
    lt = np.maximum(A[..., :2], B[..., :2])
    rb = np.minimum(A[..., 2:], B[..., 2:])
    inter = np.clip(rb - lt, 0, None).prod(-1)
    area = lambda X: (X[..., 2] - X[..., 0]) * (X[..., 3] - X[..., 1])  # noqa: E731
    return inter / np.maximum(area(A) + area(B) - inter, 1e-12)


def parse_label_file(text: str, n_classes: int) -> list[Box]:
    boxes = []
    for ln, line in enumerate(text.splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        if len(parts) != 5:
            raise ValueError(f"line {ln}: expected 'class cx cy w h', got {line!r}")
        c = int(parts[0])
        if not 0 <= c < n_classes:
            raise ValueError(f"line {ln}: class id {c} not in 0..{n_classes - 1}")
        cx, cy, w, h = (float(v) for v in parts[1:])
        if not all(0.0 <= v <= 1.0 for v in (cx, cy, w, h)):
            raise ValueError(f"line {ln}: coordinates must be normalised to [0, 1]")
        boxes.append(Box(c, cx, cy, w, h))
    return boxes


def match_image(gt: Sequence[Box], pred: Sequence[Box]) -> np.ndarray:
    """TP matrix [n_pred, n_iou]: greedy by confidence, same class, each GT used once per IoU threshold."""
    tp = np.zeros((len(pred), len(IOU_THRESHOLDS)), dtype=bool)
    if not gt or not pred:
        return tp
    order = np.argsort([-p.conf for p in pred], kind="stable")
    ious = iou_matrix([pred[i] for i in order], gt)
    same = np.array([[pred[i].cls == g.cls for g in gt] for i in order])
    for t, thr in enumerate(IOU_THRESHOLDS):
        used = np.zeros(len(gt), dtype=bool)
        for row, i in enumerate(order):
            cand = np.where(same[row] & ~used & (ious[row] >= thr))[0]
            if cand.size:
                j = cand[np.argmax(ious[row, cand])]
                used[j] = True
                tp[i, t] = True
    return tp


def ap101(recall: np.ndarray, precision: np.ndarray) -> float:
    """COCO-style AP (as in pycocotools): make precision monotonically non-increasing, then for each of
    101 recall points r take the precision at the first operating point whose recall >= r (0 if none)."""
    if recall.size == 0:
        return 0.0
    q = np.maximum.accumulate(precision[::-1])[::-1]
    idx = np.searchsorted(recall, np.linspace(0, 1, 101), side="left")
    return float(np.mean(np.where(idx < len(q), q[np.minimum(idx, len(q) - 1)], 0.0)))


def evaluate(gt: Mapping[str, list[Box]], pred: Mapping[str, list[Box]], names: Mapping[int, str]) -> dict[str, Any]:
    nc = len(names)
    confs, classes, tps = [], [], []
    support = np.zeros(nc, dtype=int)
    cm = np.zeros((nc + 1, nc + 1), dtype=int)       # rows: predicted (last = background), cols: true
    for key, g in gt.items():
        p = pred.get(key, [])
        for b in g:
            support[b.cls] += 1
        tp = match_image(g, p)
        confs += [x.conf for x in p]
        classes += [x.cls for x in p]
        tps.append(tp)
        # confusion matrix: class-agnostic IoU matching at CM_IOU among predictions >= CM_CONF
        pk = [x for x in p if x.conf >= CM_CONF]
        ious = iou_matrix(pk, g)
        used_p, used_g = set(), set()
        for i, j in sorted(((i, j) for i in range(len(pk)) for j in range(len(g)) if ious[i, j] >= CM_IOU),
                           key=lambda ij: -ious[ij]):
            if i not in used_p and j not in used_g:
                used_p.add(i)
                used_g.add(j)
                cm[pk[i].cls, g[j].cls] += 1
        for i in set(range(len(pk))) - used_p:
            cm[pk[i].cls, nc] += 1                     # false positive (background)
        for j in set(range(len(g))) - used_g:
            cm[nc, g[j].cls] += 1                      # missed object (false negative)
    conf = np.array(confs)
    cls = np.array(classes, dtype=int)
    tp = np.concatenate(tps) if tps and sum(len(t) for t in tps) else np.zeros((0, len(IOU_THRESHOLDS)), bool)
    per_class, curves = [], {}
    for c in range(nc):
        m = cls == c
        order = np.argsort(-conf[m], kind="stable")
        tpc, confc = tp[m][order], conf[m][order]
        n_gt = int(support[c])
        cum_tp = np.cumsum(tpc, axis=0)
        cum_fp = np.cumsum(~tpc, axis=0)
        aps = []
        for t in range(len(IOU_THRESHOLDS)):
            rec = cum_tp[:, t] / n_gt if n_gt else np.zeros(len(tpc))
            prec = cum_tp[:, t] / np.maximum(cum_tp[:, t] + cum_fp[:, t], 1)
            aps.append(ap101(rec, prec) if n_gt else float("nan"))
            if t == 0 and n_gt:
                curves[names[c]] = {"recall": rec.round(4).tolist(), "precision": prec.round(4).tolist()}
        row: dict[str, Any] = {"class_id": c, "class": names[c], "support": n_gt, "predictions": int(m.sum()),
                               "AP50": _num(aps[0]), "AP50_95": _num(float(np.nanmean(aps)) if n_gt else float("nan"))}
        for th in REPORT_CONF:
            keep = confc >= th
            tp_n = int(tpc[keep, 0].sum())
            fp_n = int(keep.sum() - tp_n)
            fn_n = n_gt - tp_n
            p = tp_n / (tp_n + fp_n) if tp_n + fp_n else None
            r = tp_n / n_gt if n_gt else None
            f1 = 2 * p * r / (p + r) if p and r else (0.0 if p is not None and r is not None else None)
            row[f"@{th:.2f}"] = {"TP": tp_n, "FP": fp_n, "FN": fn_n, "precision": _num(p), "recall": _num(r),
                                 "F1": _num(f1)}
        per_class.append(row)
    with_support = [r for r in per_class if r["support"]]
    overall: dict[str, Any] = {
        "images": len(gt), "objects": int(support.sum()), "predictions": int(len(conf)),
        "mAP50": _num(float(np.mean([r["AP50"] for r in with_support]))) if with_support else None,
        "mAP50_95": _num(float(np.mean([r["AP50_95"] for r in with_support]))) if with_support else None,
    }
    for th in REPORT_CONF:
        k = f"@{th:.2f}"
        TP = sum(r[k]["TP"] for r in per_class)
        FP = sum(r[k]["FP"] for r in per_class)
        FN = sum(r[k]["FN"] for r in per_class)
        P = TP / (TP + FP) if TP + FP else None
        R = TP / (TP + FN) if TP + FN else None
        overall[k] = {"TP": TP, "FP": FP, "FN": FN, "precision": _num(P), "recall": _num(R),
                      "F1": _num(2 * P * R / (P + R)) if P and R else None}
    hit = tp[:, 0] if len(tp) else np.zeros(0, bool)
    return {"status": "OK", "overall": overall, "per_class": per_class, "confusion_matrix": cm.tolist(),
            "confusion_matrix_axes": {"rows": "predicted", "cols": "true", "last_index": "background",
                                      "iou": CM_IOU, "conf": CM_CONF},
            "pr_curves_iou50": curves,
            "confidence": {"tp": np.sort(conf[hit]).round(4).tolist(), "fp": np.sort(conf[~hit]).round(4).tolist()}}


def _num(v: float | None) -> float | None:
    return None if v is None or (isinstance(v, float) and np.isnan(v)) else round(float(v), 4)


def predictions_from_frames(frames: Sequence[FrameResult]) -> dict[str, list[Box]]:
    return {Path(f.source).stem: [Box(d.class_id, *d.bbox_xywhn, conf=d.confidence) for d in f.detections]
            for f in frames}


def write_outputs(result: dict[str, Any], names: Mapping[int, str], out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    (out / "metrics.json").write_text(json.dumps(result, indent=1, allow_nan=False))
    if result.get("status") != "OK":
        return
    with (out / "per_class_metrics.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["class_id", "class", "support", "predictions", "AP50", "AP50_95", "P@0.25", "R@0.25", "F1@0.25",
                    "TP@0.25", "FP@0.25", "FN@0.25"])
        for r in result["per_class"]:
            k = r["@0.25"]
            w.writerow([r["class_id"], r["class"], r["support"], r["predictions"], r["AP50"], r["AP50_95"],
                        k["precision"], k["recall"], k["F1"], k["TP"], k["FP"], k["FN"]])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = [names[i] for i in range(len(names))] + ["background"]
    fig, ax = plt.subplots(figsize=(11, 9))
    ax.imshow(np.array(result["confusion_matrix"]), cmap="Blues")
    ax.set_xticks(range(len(labels)), labels, rotation=90, fontsize=7)
    ax.set_yticks(range(len(labels)), labels, fontsize=7)
    ax.set_xlabel("true")
    ax.set_ylabel("predicted")
    ax.set_title(f"Confusion matrix (IoU {CM_IOU}, conf >= {CM_CONF})")
    fig.tight_layout()
    fig.savefig(out / "confusion_matrix.png", dpi=120)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 6))
    for name, c in result["pr_curves_iou50"].items():
        ax.plot(c["recall"], c["precision"], label=name, lw=1.2)
    ax.set_xlabel("recall")
    ax.set_ylabel("precision")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1.02)
    ax.set_title("Precision-recall per class (IoU 0.50)")
    ax.legend(fontsize=6, ncol=2)
    fig.tight_layout()
    fig.savefig(out / "precision_recall.png", dpi=120)
    plt.close(fig)


def not_available(reason: str) -> dict[str, Any]:
    return {"status": "NOT AVAILABLE", "reason": reason,
            "note": "No metric is computed without independent, human-reviewed ground truth. "
                    "Model predictions are never used as labels."}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--detections", type=Path, required=True)
    ap.add_argument("--labels", type=Path, help="directory with <image-stem>.txt YOLO labels (human-reviewed)")
    ap.add_argument("--uncertain", type=Path, help="text file listing image stems excluded as ambiguous")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    meta, frames = frames_from_json(a.detections.read_text())
    names = normalize_names(meta["class_names"])
    if not a.labels or not a.labels.is_dir() or not any(a.labels.glob("*.txt")):
        result = not_available("no independent ground-truth label files were provided")
    else:
        excluded = set(a.uncertain.read_text().split()) if a.uncertain else set()
        preds = predictions_from_frames(frames)
        gt = {f.stem: parse_label_file(f.read_text(), len(names)) for f in sorted(a.labels.glob("*.txt"))
              if f.stem not in excluded}
        missing = sorted(set(gt) - set(preds))
        if missing:
            raise SystemExit(f"labels without detections (run inference on these images first): {missing[:5]}")
        result = evaluate(gt, preds, names)
        result["excluded_uncertain"] = sorted(excluded)
    write_outputs(result, names, a.out)
    print(json.dumps({k: result[k] for k in ("status",)} | ({"overall": result["overall"]} if "overall" in result
                                                             else {"reason": result["reason"]})))


if __name__ == "__main__":
    main()
