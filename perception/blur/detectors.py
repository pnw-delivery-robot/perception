"""Detectors that find what must be blurred. Each takes a BGR uint8 image and returns boxes (x0, y0, x1, y1, kind).

Licences (checked 2026-12-02): OpenCV Apache-2.0; YuNet face model MIT (opencv_zoo, models/face_detection_yunet);
RF-DETR Nano Apache-2.0 (never `rfdetr[plus]`). No AGPL code (no Ultralytics/YOLO).

Model weights are downloaded by a person into weights/ (git-ignored), never committed:
  YuNet for OpenCV 5.x: face_detection_yunet_2026may.onnx from github.com/opencv/opencv_zoo, models/face_detection_yunet
"""
from __future__ import annotations

from typing import Protocol

import numpy as np

Box = tuple[int, int, int, int, str]

VEHICLES = {"car", "truck", "bus", "motorcycle"}


class Detector(Protocol):
    name: str

    def __call__(self, bgr: np.ndarray) -> list[Box]: ...


class FaceDetector:
    """OpenCV YuNet. The low score threshold is on purpose: a false blur costs little, a missed face a lot."""
    name = "yunet"

    def __init__(self, model_path: str, score_threshold: float = 0.5):
        import cv2
        self._cv2 = cv2
        self.det = cv2.FaceDetectorYN.create(model_path, "", (320, 320), score_threshold=score_threshold)

    def __call__(self, bgr: np.ndarray) -> list[Box]:
        h, w = bgr.shape[:2]
        self.det.setInputSize((w, h))
        _, faces = self.det.detect(bgr)
        if faces is None:
            return []
        return [(int(f[0]), int(f[1]), int(f[0] + f[2]), int(f[1] + f[3]), "face") for f in faces]


class ObjectDetector:
    """RF-DETR Nano (COCO). The head region of every person box, and the lower half of every vehicle box (where
    plates are: no permissively licensed plate detector was found, so this blurs more than the plate)."""
    name = "rfdetr-nano"

    def __init__(self, threshold: float = 0.3, head_fraction: float = 0.25):
        from rfdetr import RFDETRNano  # Apache-2.0
        self.model, self.threshold, self.head = RFDETRNano(), threshold, head_fraction
        self.names = getattr(self.model, "class_names", None) or {}

    def __call__(self, bgr: np.ndarray) -> list[Box]:
        from PIL import Image
        dets = self.model.predict(Image.fromarray(bgr[:, :, ::-1].copy()), threshold=self.threshold)
        out: list[Box] = []
        for (x0, y0, x1, y1), c in zip(dets.xyxy, dets.class_id):
            name = self.names.get(int(c), str(c))
            if name == "person":
                out.append((int(x0), int(y0), int(x1), int(y0 + (y1 - y0) * self.head), "head"))
            elif name in VEHICLES:
                out.append((int(x0), int((y0 + y1) / 2), int(x1), int(y1), "plate_region"))
        return out
