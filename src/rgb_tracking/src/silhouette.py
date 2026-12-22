"""Fit the silhouette of an upright mesh to a segmented RGB detection."""

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .masks import foreground, overlap

# Each yaw hypothesis rotates the support directions by one index.
ANGLES = np.arange(48) * (2 * np.pi / 48)
DIRECTIONS = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))
INDEX = np.arange(len(ANGLES))
ROTATED = DIRECTIONS[INDEX[None, :] - INDEX[:, None]]


def _coarse(points, slope, edges, projection, mask):
    """Search yaw globally, solving XY analytically from opposing sides."""
    sample = points[::max(1, len(points) // 400)]
    normals = np.empty((*ROTATED.shape[:2], 3), np.float32)
    normals[:, :, :2], normals[:, :, 2] = ROTATED, slope
    offsets = edges - (normals @ sample.T).max(axis=2)
    centers = offsets @ DIRECTIONS * (2 / len(DIRECTIONS))
    errors = np.abs(offsets - centers @ DIRECTIONS.T).mean(axis=1)
    # Convex outlines can agree while the interior differs. Penalise projected
    # surface samples outside the observed foreground, allowing for pixel noise.
    xyz = np.empty((len(ANGLES), len(sample), 3))
    rotations = ROTATED[:, [0, len(ANGLES) // 4]]
    xyz[:, :, :2] = sample[:, :2] @ rotations.transpose(0, 2, 1) + centers[:, None, :]
    xyz[:, :, 2] = sample[:, 2]
    pixels = xyz @ projection[:, :3].T + projection[:, 3]
    uv = np.rint(pixels[:, :, :2] / np.maximum(pixels[:, :, 2:], 1.e-6)).astype(int)
    u, v = np.clip(uv, 0, np.array(mask.shape[::-1]) - 1).transpose(2, 0, 1)
    inside = cv2.dilate(mask, np.ones((5, 5), np.uint8))[v, u]
    best = np.argmin(errors + .02 * (1 - inside.mean(axis=1)))
    if inside[best].mean() < .55:
        return None
    return centers[best], ANGLES[best]


def _refine(points, slope, edges, xy, yaw):
    """Jointly refine pose using the world-space contacts with each tangent plane."""
    for _ in range(4):
        c, s = np.cos(yaw), np.sin(yaw)
        axes = DIRECTIONS @ np.array([[c, -s], [s, c]])
        projection = np.column_stack((axes, slope)).astype(np.float32) @ points.T
        index = projection.argmax(axis=1)
        contacts = points[index]
        residual = edges - projection[INDEX, index] - DIRECTIONS @ xy
        twist = axes[:, 1] * contacts[:, 0] - axes[:, 0] * contacts[:, 1]
        jacobian = np.column_stack((DIRECTIONS, twist))
        weight = np.minimum(1., .003 / np.maximum(abs(residual), 1e-8))
        step = np.linalg.lstsq(jacobian * weight[:, None], residual * weight, rcond=None)[0]
        xy += step[:2]
        yaw += np.clip(step[2], -.15, .15)
    if np.median(abs(residual)) > .006 or np.mean(abs(residual)) > .010:
        return None
    return xy, (yaw + np.pi) % (2 * np.pi) - np.pi


def fit_silhouette(points, box, info, transform, plane_z, frame):
    """Estimate the model origin on the support plane and its yaw, in radians."""
    if not box.fully_visible or points is None:
        return None
    mask = foreground(box, frame)
    if mask is None or mask.shape != (info.height, info.width):
        return None
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < 100:
        return None
    points = np.ascontiguousarray(points[::max(1, len(points) // 4000)], dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 4 or not np.isfinite(points).all():
        return None
    k = np.asarray(info.k).reshape(3, 3)
    t, q = transform.translation, transform.rotation
    origin = np.array([t.x, t.y, t.z - plane_z])
    quaternion = [q.x, q.y, q.z, q.w]
    if (not np.isfinite([*k.flat, *quaternion, *origin]).all() or np.linalg.norm(quaternion) < 1e-6
            or min(k[0, 0], k[1, 1]) <= 0 or origin[2] <= points[:, 2].max()):
        return None
    # Project contour rays onto the support plane, then construct tangent planes
    # through the optical centre and the extremes of the projected outline.
    rotation = Rotation.from_quat(quaternion)
    rays = (contour[:, 0] - k[:2, 2]) / np.diag(k)[:2]
    rays = rotation.apply(np.column_stack((rays, np.ones(len(rays)))))
    if np.max(rays[:, 2]) >= -.1:
        return None
    footprint = -rays[:, :2] * (origin[2] / rays[:, 2:3])
    supports = (DIRECTIONS @ footprint.T).max(axis=1)
    slope, edges = supports / origin[2], supports + DIRECTIONS @ origin[:2]
    projection = k @ rotation.as_matrix().T @ np.column_stack((np.eye(3), -origin))
    guess = _coarse(points, slope, edges, projection, mask)
    fit = None if guess is None else _refine(points, slope, edges, *guess)
    # A similarly sized outline can hide a different body, especially in oblique views.
    if fit is None or overlap(points, projection, mask, *fit) < .62:
        return None
    return fit
