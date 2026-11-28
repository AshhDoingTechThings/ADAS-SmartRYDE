"""Camera frame -> bounded browser JPEG."""
from __future__ import annotations

import io

import numpy as np
from PIL import Image


class FrameTooLarge(ValueError):
    pass


def encode_jpeg(rgb: np.ndarray, max_width: int, quality: int, max_bytes: int) -> tuple[bytes, int, int]:
    """Downscale (keeping aspect) to ``max_width`` and JPEG-encode. Raises FrameTooLarge above ``max_bytes``."""
    img = Image.fromarray(np.ascontiguousarray(rgb, dtype=np.uint8))
    if img.width > max_width:
        h = max(1, round(img.height * max_width / img.width))
        img = img.resize((max_width, h), Image.Resampling.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality, optimize=False)
    data = buf.getvalue()
    if len(data) > max_bytes:
        raise FrameTooLarge(f"encoded frame {len(data)} B exceeds limit {max_bytes} B")
    return data, img.width, img.height
