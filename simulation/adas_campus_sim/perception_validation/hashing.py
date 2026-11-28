"""Exact and perceptual image hashes for duplicate / near-duplicate detection.

* ``sha256_file``: byte-identical files.
* ``phash``: 64-bit DCT perceptual hash (32x32 grayscale, low 8x8 frequencies, median threshold).
  Robust to resizing, JPEG re-encoding and mild colour changes.
* ``dhash``: 64-bit gradient hash (9x8), a second, independent opinion.

Only numpy and Pillow are used, so the functions are testable without OpenCV or PyTorch.
"""
from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
from PIL import Image


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _dct_matrix(n: int) -> np.ndarray:
    k = np.arange(n)
    m = np.cos(np.pi * (2 * k[None, :] + 1) * k[:, None] / (2 * n)) * np.sqrt(2.0 / n)
    m[0, :] = np.sqrt(1.0 / n)
    return m


_D32 = _dct_matrix(32)


def _gray(img: Image.Image | np.ndarray, size: tuple[int, int]) -> np.ndarray:
    if isinstance(img, np.ndarray):
        img = Image.fromarray(img)
    return np.asarray(img.convert("L").resize(size, Image.Resampling.LANCZOS), dtype=np.float64)


def phash(img: Image.Image | np.ndarray) -> int:
    g = _gray(img, (32, 32))
    low = (_D32 @ g @ _D32.T)[:8, :8].flatten()
    bits = low > np.median(low[1:])            # DC term excluded from the threshold
    return int("".join("1" if b else "0" for b in bits), 2)


def dhash(img: Image.Image | np.ndarray) -> int:
    g = _gray(img, (9, 8))
    bits = (g[:, 1:] > g[:, :-1]).flatten()
    return int("".join("1" if b else "0" for b in bits), 2)


def hamming(a: int, b: int) -> int:
    return int(bin(a ^ b).count("1"))


def grid_tiles(img: Image.Image, rows: int, cols: int) -> list[Image.Image]:
    """Split a plotted batch mosaic (Ultralytics train/val_batch*.jpg) into its grid tiles."""
    w, h = img.size
    tw, th = w // cols, h // rows
    return [img.crop((c * tw, r * th, (c + 1) * tw, (r + 1) * th)) for r in range(rows) for c in range(cols)]


def tile_is_empty(tile: Image.Image) -> bool:
    """Unused mosaic slots are flat (Ultralytics pads with a uniform colour)."""
    return float(np.asarray(tile.convert("L"), dtype=np.float32).std()) < 3.0
