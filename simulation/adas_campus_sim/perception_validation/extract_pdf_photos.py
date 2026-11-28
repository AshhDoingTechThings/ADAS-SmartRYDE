"""Crop the photographs out of scanned document pages (white paper, photos in grids).

    python -m perception_validation.extract_pdf_photos <pages_dir> <out_dir> [--json manifest.json]

Pages are PNG renders (e.g. ``pdftoppm -r 213 -png doc.pdf pages/page``). A photo is a
large non-white region; touching photos in a grid are separated recursively along white
gutters. Near-blank frames (placeholders) are skipped. The photos are copied unchanged
(no resampling) so that later inference sees the scan as it is.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from PIL import Image

PAPER = 200          # gray level above which a pixel counts as paper
GUTTER_INK = 0.12    # a row/column with less non-paper than this is a gutter between photos
DENSE_INK = 0.55     # photo rows/columns are mostly non-paper; caption text and stamps are not
MIN_W, MIN_H = 300, 250
MIN_STD = 18.0       # photos have texture ...
MIN_FILL = 0.5       # ... and are mostly non-paper; an empty placeholder frame with a caption is not


@dataclass(frozen=True)
class Crop:
    page: str
    index: int
    x: int
    y: int
    w: int
    h: int
    file: str


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) runs of True values in a 1-D boolean array."""
    out, start = [], None
    for i, v in enumerate(mask):
        if v and start is None:
            start = i
        elif not v and start is not None:
            out.append((start, i))
            start = None
    if start is not None:
        out.append((start, len(mask)))
    return out


def bounding_regions(gray: np.ndarray) -> list[tuple[int, int, int, int]]:
    """(x, y, w, h) boxes of photo blocks: connected components of a morphologically closed
    "not paper" mask. A grid of touching photos comes out as one block (split later)."""
    import cv2  # local import: only extraction needs OpenCV

    mask = cv2.morphologyEx((gray < PAPER).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    _, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    return [(int(x), int(y), int(w), int(h)) for x, y, w, h, area in stats[1:]
            if w >= MIN_W and h >= MIN_H and area > 0.5 * w * h]


def _ink(region: np.ndarray, axis: int) -> np.ndarray:
    """Fraction of non-paper pixels per column (axis=0) or per row (axis=1)."""
    return (region < PAPER).mean(axis=axis)


Rect = tuple[int, int, int, int]


def split_on_gutters(gray: np.ndarray, box: Rect, depth: int = 0) -> list[Rect]:
    """Recursively split a block along interior gutters: columns/rows that are almost all paper.
    Photos are dense (most pixels darker than paper); a gutter is the opposite along its length."""
    x, y, w, h = box
    region = gray[y:y + h, x:x + w]
    for axis, length in ((0, w), (1, h)):            # vertical gutters (columns) first, then rows
        for a, b in _runs(_ink(region, axis) < GUTTER_INK):
            if b - a >= 3 and a > 0.15 * length and b < 0.85 * length:
                parts = [(x, y, a, h), (x + b, y, w - b, h)] if axis == 0 else [(x, y, w, a), (x, y + b, w, h - b)]
                if depth >= 6:
                    return [box]
                return [p for part in parts if part[2] >= MIN_W and part[3] >= MIN_H
                        for p in split_on_gutters(gray, part, depth + 1)]
    return [box]


def trim(gray: np.ndarray, box: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
    """Shrink a box to its dense core, dropping caption text lines and stamps along the edges
    (sparse ink) that the morphological closing glued onto the photo."""
    x, y, w, h = box
    region = gray[y:y + h, x:x + w]
    cols = np.where(_ink(region, 0) > DENSE_INK)[0]
    rows = np.where(_ink(region, 1) > DENSE_INK)[0]
    if cols.size == 0 or rows.size == 0:
        return box
    return x + int(cols[0]), y + int(rows[0]), int(cols[-1] - cols[0] + 1), int(rows[-1] - rows[0] + 1)


def extract(pages_dir: Path, out_dir: Path) -> list[Crop]:
    out_dir.mkdir(parents=True, exist_ok=True)
    crops: list[Crop] = []
    for page in sorted(pages_dir.glob("*.png")):
        rgb = Image.open(page).convert("RGB")
        gray = np.asarray(rgb.convert("L"), dtype=np.float32)
        n = 0
        for region in bounding_regions(gray):
            for box in split_on_gutters(gray, region):
                bx, by, bw, bh = trim(gray, box)
                core = gray[by:by + bh, bx:bx + bw]
                if bw < MIN_W or bh < MIN_H or core.std() < MIN_STD or (core < PAPER).mean() < MIN_FILL:
                    continue
                n += 1
                name = f"{page.stem}_photo{n}.png"
                rgb.crop((bx, by, bx + bw, by + bh)).save(out_dir / name)
                crops.append(Crop(page.name, n, bx, by, bw, bh, name))
    return crops


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pages_dir", type=Path)
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    crops = extract(a.pages_dir, a.out_dir)
    for c in crops:
        print(f"{c.page} #{c.index}: {c.w}x{c.h} at ({c.x},{c.y}) -> {c.file}")
    if a.json:
        a.json.write_text(json.dumps([asdict(c) for c in crops], indent=2))


if __name__ == "__main__":
    main()
