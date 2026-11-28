"""Build a human-annotation task (CVAT "YOLO 1.1" import / Roboflow YOLO upload) from raw images.

    python -m perception_validation.annotation_task --images <dir> --names-from <frame_detections.json> \
        --out <LOCAL task dir> [--dedup-phash 10]

Creates  obj.names  obj.data  train.txt  data/<images>  data/<stem>.txt (EMPTY)  README.txt
The label files are deliberately empty: annotators start from nothing, so the existing model's
predictions can never leak into the ground truth. Near-duplicate images (pHash) are skipped so
the same scene is not labelled and counted twice. The task directory holds raw images and must
stay outside the repository (git-ignored).
"""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

from PIL import Image

from .detections import normalize_names
from .hashing import hamming, phash

IMAGE_EXT = {".jpg", ".jpeg", ".png"}


def build(images: Path, names: dict[int, str], out: Path, dedup_phash: int = 10) -> dict[str, list[str]]:
    data = out / "data"
    data.mkdir(parents=True, exist_ok=True)
    kept: list[tuple[str, int]] = []
    skipped: list[str] = []
    for f in sorted(p for p in images.iterdir() if p.suffix.lower() in IMAGE_EXT):
        h = phash(Image.open(f))
        dup = next((k for k, kh in kept if hamming(h, kh) <= dedup_phash), None)
        if dup:
            skipped.append(f"{f.name} (near-duplicate of {dup})")
            continue
        kept.append((f.name, h))
        shutil.copy2(f, data / f.name)
        (data / f"{f.stem}.txt").write_text("")
    (out / "obj.names").write_text("".join(f"{names[i]}\n" for i in range(len(names))))
    (out / "obj.data").write_text(f"classes = {len(names)}\nnames = obj.names\ntrain = train.txt\n")
    (out / "train.txt").write_text("".join(f"data/{n}\n" for n, _ in kept))
    (out / "README.txt").write_text(
        "Human annotation task for ADAS-SmartRYDE real-world validation.\n"
        "Follow test_results/real_world_yolo/ANNOTATION_GUIDE.md. Labels start EMPTY on purpose:\n"
        "do not import model predictions. List ambiguous images in uncertain.txt (one stem per line).\n")
    (out / "uncertain.txt").touch()
    return {"kept": [n for n, _ in kept], "skipped": skipped}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--images", type=Path, required=True)
    ap.add_argument("--names-from", type=Path, required=True, help="frame_detections.json (checkpoint class names)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--dedup-phash", type=int, default=10)
    a = ap.parse_args()
    names = normalize_names(json.loads(a.names_from.read_text())["meta"]["class_names"])
    r = build(a.images, names, a.out, a.dedup_phash)
    print(f"{len(r['kept'])} images to annotate, {len(r['skipped'])} skipped: {r['skipped']}")


if __name__ == "__main__":
    main()
