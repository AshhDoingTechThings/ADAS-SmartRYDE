"""Hashing, duplicate detection and PDF photo extraction (no PyTorch / ROS needed)."""
from __future__ import annotations

import numpy as np
import pytest
from PIL import Image, ImageDraw

from perception_validation.hashing import dhash, grid_tiles, hamming, phash, tile_is_empty


def _scene(seed: int) -> Image.Image:
    rng = np.random.default_rng(seed)
    return Image.fromarray((rng.random((64, 64, 3)) * 255).astype(np.uint8)).resize((256, 256))


def test_perceptual_hash_survives_resize_and_jpeg_but_separates_scenes(tmp_path):
    a = _scene(1)
    p = tmp_path / "a.jpg"
    a.resize((180, 180)).save(p, quality=60)
    b = Image.open(p)
    assert hamming(phash(a), phash(b)) <= 6 and hamming(dhash(a), dhash(b)) <= 10
    assert hamming(phash(a), phash(_scene(2))) > 16


def test_grid_tiles_and_empty_slots():
    mosaic = Image.new("RGB", (400, 400), (114, 114, 114))
    mosaic.paste(_scene(3).resize((100, 100)), (100, 0))
    tiles = grid_tiles(mosaic, 4, 4)
    assert len(tiles) == 16 and not tile_is_empty(tiles[1]) and tile_is_empty(tiles[0])


def test_pdf_photo_extraction_splits_a_grid(tmp_path):
    pytest.importorskip("cv2")
    from perception_validation.extract_pdf_photos import extract
    page = Image.new("RGB", (1400, 1800), "white")
    draw = ImageDraw.Draw(page)
    draw.text((100, 60), "Caption text that must not become a photo", fill="black")
    for i, (x, y) in enumerate(((100, 200), (720, 200), (100, 900), (720, 900))):
        page.paste(_scene(10 + i).resize((600, 650)), (x, y))              # 20 px gutters between photos
    (tmp_path / "pages").mkdir()
    page.save(tmp_path / "pages" / "page-1.png")
    crops = extract(tmp_path / "pages", tmp_path / "out")
    assert len(crops) == 4
    assert all(abs(c.w - 600) <= 4 and abs(c.h - 650) <= 4 for c in crops)
    assert min(c.y for c in crops) >= 190            # the caption line above the grid is not part of a photo
