"""Duplicate and dataset-leakage audit across the available image sets.

    python -m perception_validation.leakage --runs <simulation/runs> --pdf-photos <dir> \
        [--video <output_video.mp4>] --out <leakage.json>

Sets compared (whatever exists):
  pdf          photos cropped from the VJIT Green Campus document (candidate independent test images)
  predictions  runs/.../result/predict/*.jpg - Roboflow dataset images with old-model boxes drawn in
  val_tiles    tiles of train4 val_batch*_labels.jpg - validation-split images (ground-truth boxes drawn)
  train_tiles  tiles of train4 train_batch136x.jpg - late-epoch training images (no mosaic, light augmentation)
  video        frames sampled from output_video.mp4 (old-model boxes burned in)

Every image gets a SHA-256, pHash and dHash. A pair is a NEAR-DUPLICATE when both perceptual
distances are small (pHash <= 10 and dHash <= 14 of 64 bits); drawn boxes on both sides raise the
distances, so near-misses (pHash <= 16) are listed as CANDIDATES for visual confirmation.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from PIL import Image

from .hashing import dhash, grid_tiles, hamming, phash, sha256_file, tile_is_empty

NEAR_PHASH, NEAR_DHASH, CANDIDATE_PHASH = 10, 14, 16


@dataclass
class Item:
    set: str
    id: str
    sha256: str | None
    phash: int
    dhash: int


@dataclass
class Match:
    a: str
    b: str
    phash_distance: int
    dhash_distance: int
    verdict: str            # "exact" | "near-duplicate" | "candidate"


def _item(set_name: str, ident: str, img: Image.Image, sha: str | None = None) -> Item:
    return Item(set_name, ident, sha, phash(img), dhash(img))


def collect(runs: Path | None, pdf_photos: Path | None, video: Path | None, video_step_s: float = 1.0) -> list[Item]:
    items: list[Item] = []
    if pdf_photos and pdf_photos.is_dir():
        for f in sorted(pdf_photos.glob("*.png")):
            items.append(_item("pdf", f.name, Image.open(f), sha256_file(f)))
    if runs and runs.is_dir():
        for f in sorted(runs.glob("**/result/predict/*.jpg")):
            items.append(_item("predictions", f.name, Image.open(f), sha256_file(f)))
        train4 = next(iter(sorted(runs.glob("**/detect/train4"))), None)
        if train4 is not None:
            for kind, pattern in (("val_tiles", "val_batch*_labels.jpg"), ("train_tiles", "train_batch136*.jpg")):
                for f in sorted(train4.glob(pattern)):
                    for i, tile in enumerate(grid_tiles(Image.open(f), 4, 4)):
                        if not tile_is_empty(tile):
                            items.append(_item(kind, f"{f.stem}#{i:02d}", tile))
    if video and video.is_file():
        import cv2  # only needed for video
        cap = cv2.VideoCapture(str(video))
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        step = max(1, round(fps * video_step_s))
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for idx in range(0, n, step):
            cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
            ok, frame = cap.read()
            if ok:
                items.append(_item("video", f"frame{idx:05d}@{idx / fps:.1f}s", Image.fromarray(frame[:, :, ::-1])))
    return items


def compare(items: list[Item], pairs: list[tuple[str, str]]) -> list[Match]:
    """Compare set pairs; ('pdf', 'pdf') compares a set with itself (duplicates within it)."""
    out: list[Match] = []
    for sa, sb in pairs:
        A = [i for i in items if i.set == sa]
        B = [i for i in items if i.set == sb]
        for ia, a in enumerate(A):
            for b in (B[ia + 1:] if sa == sb else B):
                pd, dd = hamming(a.phash, b.phash), hamming(a.dhash, b.dhash)
                if a.sha256 and a.sha256 == b.sha256:
                    verdict = "exact"
                elif pd <= NEAR_PHASH and dd <= NEAR_DHASH:
                    verdict = "near-duplicate"
                elif pd <= CANDIDATE_PHASH:
                    verdict = "candidate"
                else:
                    continue
                out.append(Match(f"{sa}:{a.id}", f"{sb}:{b.id}", pd, dd, verdict))
    return sorted(out, key=lambda m: (m.phash_distance, m.dhash_distance))


PAIRS = [("pdf", "pdf"), ("pdf", "predictions"), ("pdf", "val_tiles"), ("pdf", "train_tiles"), ("pdf", "video"),
         ("predictions", "val_tiles"), ("predictions", "train_tiles"), ("video", "predictions"),
         ("video", "val_tiles"), ("video", "train_tiles"), ("val_tiles", "train_tiles")]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=Path)
    ap.add_argument("--pdf-photos", type=Path)
    ap.add_argument("--video", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    items = collect(a.runs, a.pdf_photos, a.video)
    matches = compare(items, PAIRS)
    counts = {s: sum(1 for i in items if i.set == s) for s in dict.fromkeys(i.set for i in items)}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps({
        "thresholds": {"near_phash": NEAR_PHASH, "near_dhash": NEAR_DHASH, "candidate_phash": CANDIDATE_PHASH},
        "set_sizes": counts,
        "matches": [asdict(m) for m in matches],
        "items": [{**asdict(i), "phash": f"{i.phash:016x}", "dhash": f"{i.dhash:016x}"} for i in items],
    }, indent=1))
    print("set sizes:", counts)
    for m in matches:
        print(f"{m.verdict:15s} pH={m.phash_distance:2d} dH={m.dhash_distance:2d}  {m.a}  <->  {m.b}")


if __name__ == "__main__":
    main()
