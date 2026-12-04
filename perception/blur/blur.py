"""Blur boxes in an image, fail-closed."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

MARGIN = 0.2   # each box grows by this fraction of its size on every side


@dataclass
class BlurResult:
    boxes: list = field(default_factory=list)   # the expanded boxes that were blurred
    full_frame: bool = False                      # a detector failed: the whole frame was blurred
    error: str = ""


def expand(box, width: int, height: int, margin: float = MARGIN) -> tuple[int, int, int, int]:
    x0, y0, x1, y1 = box[:4]
    mx, my = (x1 - x0) * margin, (y1 - y0) * margin
    return (max(0, int(x0 - mx)), max(0, int(y0 - my)), min(width, int(np.ceil(x1 + mx))),
            min(height, int(np.ceil(y1 + my))))


def pixelate(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, blocks: int = 8) -> None:
    """Replace a region, in place, with a coarse mosaic (blocks x blocks cells at most). Works for any channel
    count and dtype."""
    import cv2
    roi = img[y0:y1, x0:x1]
    h, w = roi.shape[:2]
    if h == 0 or w == 0:
        return
    small = cv2.resize(roi, (max(1, min(blocks, w)), max(1, min(blocks, h))), interpolation=cv2.INTER_AREA)
    img[y0:y1, x0:x1] = cv2.resize(small, (w, h), interpolation=cv2.INTER_NEAREST).reshape(roi.shape)


def blur_full(img: np.ndarray) -> None:
    pixelate(img, 0, 0, img.shape[1], img.shape[0], blocks=16)


def blur_image(img: np.ndarray, bgr: np.ndarray, detectors) -> BlurResult:
    """Detect on `bgr` (a BGR uint8 view of the frame) and blur `img` (the frame as stored) in place.
    Any detector error blurs the whole frame."""
    if not detectors:
        raise ValueError("no detector given: refusing to pass frames through unblurred")
    h, w = img.shape[:2]
    res = BlurResult()
    try:
        boxes = [b for d in detectors for b in d(bgr)]
    except Exception as e:  # noqa: BLE001 - fail closed on anything
        blur_full(img)
        res.full_frame, res.error = True, f"{type(e).__name__}: {e}"
        return res
    for b in boxes:
        x0, y0, x1, y1 = expand(b, w, h)
        if x1 > x0 and y1 > y0:
            pixelate(img, x0, y0, x1, y1)
            res.boxes.append((x0, y0, x1, y1, b[4] if len(b) > 4 else ""))
    return res
