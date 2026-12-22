"""Extract the foreground and check how well a projected shape covers it."""

import cv2
import numpy as np


def _panel(inner, outer):
    """A second mask can describe just one face of the same package."""
    if inner.label != outer.label or inner.mask is None or outer.mask is None:
        return False
    if inner.width < .9 * outer.width and inner.height < .9 * outer.height:
        return False
    area = np.count_nonzero(inner.mask)
    if area == 0 or area < .45 * np.count_nonzero(outer.mask):
        return False
    return np.count_nonzero(np.logical_and(inner.mask, outer.mask)) >= .98 * area


def distinct_masks(boxes):
    """Keep full silhouettes for pose fitting and the finger clearance check."""
    if len(boxes) < 2:
        return boxes
    kept = []
    for box in sorted(boxes, key=lambda b: b.width * b.height, reverse=True):
        if not any(_panel(box, other) for other in kept):
            kept.append(box)
    return kept


def foreground(box, frame):
    mask = getattr(box, 'mask', None)
    if mask is not None:
        return (mask > 0).astype(np.uint8)
    # For box-only detectors infer foreground relative to the local background.
    if frame is None:
        return None
    h, w = frame.shape[:2]
    x, y, r, b = np.rint(np.asarray(box.bounds) * [w, h, w, h]).astype(int)
    if min(r - x, b - y) < 8 or not 0 < x < r < w or not 0 < y < b < h:
        return None
    pad = max(4, min(r - x, b - y) // 8)
    left, top = max(x - pad, 0), max(y - pad, 0)
    roi = frame[top:b + pad, left:r + pad]
    scale = min(1., 144 / max(roi.shape[:2]))
    if min(r - x, b - y) * scale < 4:
        return None
    small = cv2.resize(roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    rect = np.rint(np.array([x - left, y - top, r - x, b - y]) * scale).astype(int)
    crop, _, _ = cv2.grabCut(small, None, tuple(rect), None, None, 2, cv2.GC_INIT_WITH_RECT)
    mask = np.zeros((h, w), np.uint8)
    mask[top:b + pad, left:r + pad] = cv2.resize(crop & 1, roi.shape[1::-1], interpolation=cv2.INTER_NEAREST)
    return mask


def overlap(points, projection, mask, xy, yaw):
    """Compare the projected model and foreground in both directions, including holes."""
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    pixels = points @ (projection[:, :3] @ rotation).T + projection[:, :2] @ xy + projection[:, 3]
    uv = pixels[:, :2] / pixels[:, 2:]
    x, y, w, h = cv2.boundingRect(mask)
    scale = min(1., 96 / max(w, h))
    side = 112
    centre = np.array([x + w / 2, y + h / 2])
    transform = np.column_stack((np.eye(2) * scale, side / 2 - centre * scale))
    observed = cv2.warpAffine(mask, transform, (side, side), flags=cv2.INTER_NEAREST)
    predicted = np.zeros_like(observed)
    u, v = np.rint((uv - centre) * scale + side / 2).astype(int).clip(0, side - 1).T
    predicted[v, u] = 1
    projected = cv2.dilate(predicted, np.ones((5, 5), np.uint8))
    return cv2.countNonZero(projected & observed) / max(1, cv2.countNonZero(projected | observed))
