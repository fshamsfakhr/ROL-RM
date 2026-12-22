"""Track YOLOE detections by text label and image-space proximity."""

import os
from dataclasses import dataclass, field, replace
from math import hypot, isfinite
from pathlib import Path

from .prompts import select_classes

YOLO_ROOT = Path(os.environ.get("YOLO_ROOT", Path.home() / "yolo_home")).expanduser()
DEFAULT_WEIGHTS = YOLO_ROOT / "checkpoints/yoloe-26s-seg.pt"


@dataclass(frozen=True)
class Box:
    """Centre and size as fractions of the source image width and height."""

    cx: float
    cy: float
    width: float
    height: float
    score: float
    label: str = ""
    track_id: int = 0
    mask: object = field(default=None, compare=False, repr=False)

    @property
    def bounds(self):
        dx, dy = self.width / 2, self.height / 2
        return self.cx - dx, self.cy - dy, self.cx + dx, self.cy + dy

    @property
    def visible_sides(self):
        left, top, right, bottom = self.bounds
        return left > .012, top > .012, right < .988, bottom < .988

    @property
    def fully_visible(self):
        return all(self.visible_sides)


def distance(box, previous):
    """Reject a class change, large jump or incompatible size."""
    ratio = box.width * box.height / (previous.width * previous.height)
    if box.label != previous.label or not .25 <= ratio <= 4:
        return float("inf")
    return hypot((box.cx - previous.cx) / (.06 + previous.width / 2),
                 (box.cy - previous.cy) / (.06 + previous.height / 2))


class ObjectDetector:
    def __init__(self, weights=DEFAULT_WEIGHTS, confidence=.30):
        weights = Path(weights).expanduser()
        if not weights.is_file():
            raise ValueError(f"Weights not found at {weights}. See the repository README.")
        if not 0 < confidence <= 1:
            raise ValueError("Confidence must be greater than zero and at most one.")
        os.environ.setdefault("YOLO_CONFIG_DIR", str(YOLO_ROOT / ".config"))
        import torch
        from ultralytics import YOLO

        self.weights = weights
        self.model = YOLO(str(weights))
        self.confidence = confidence
        gpu = torch.cuda.is_available()
        self.options = {"device": 0 if gpu else "cpu", "quantize": 16 if gpu else 32, "verbose": False}
        self.next_id = 1
        self.select_target(())

    def select_target(self, labels, vocabulary=()):
        self.classes = select_classes(self.model, self.weights, labels, vocabulary)
        self.neighbors = []
        self.previous = []

    def detect(self, frame):
        result = self.model.predict(frame, conf=self.confidence, retina_masks=True, **self.options)[0]
        if result.boxes is None:
            raise ValueError("Use YOLO detection or segmentation weights that return bounding boxes.")
        height, width = frame.shape[:2]
        boxes, self.neighbors = [], []
        masks = result.masks.data.cpu().numpy() if result.masks is not None else None
        for i, (x1, y1, x2, y2, score, index) in enumerate(result.boxes.data.cpu().tolist()):
            if not all(map(isfinite, (x1, y1, x2, y2, score, index))) or x2 <= x1 or y2 <= y1:
                continue
            if score < self.confidence:
                continue
            selected = boxes if not self.classes or index in self.classes else self.neighbors
            selected.append(Box((x1 + x2) / (2 * width), (y1 + y2) / (2 * height),
                             (x2 - x1) / width, (y2 - y1) / height, score, self.model.names[int(index)],
                             mask=masks[i] if masks is not None else None))
        return self.associate(boxes)

    def associate(self, boxes):
        """Keep IDs on consecutive frames. Never extrapolate a box on a miss."""
        pairs = [(distance(box, old), i, old.track_id) for i, box in enumerate(boxes)
                 for old in self.previous]
        assigned, used = {}, set()
        for cost, i, track_id in sorted(pairs):
            if cost > 1:
                break
            if i not in assigned and track_id not in used:
                assigned[i] = track_id
                used.add(track_id)
        for i in range(len(boxes)):
            if i not in assigned:
                assigned[i] = self.next_id
                self.next_id += 1
        self.previous = [replace(box, track_id=assigned[i]) for i, box in enumerate(boxes)]
        return self.previous
