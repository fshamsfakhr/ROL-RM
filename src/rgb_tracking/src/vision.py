"""Calibrated projection of an RGB detection onto a known upright profile."""

from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from .detector import Box

POSITION_TTL_S = 4.0  # Allow time to clear tall objects before descending on a stationary target.


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def shell_geometry(target):
    heights, radii = np.asarray(target.profile_m, dtype=float).T
    return target.plate_top_z_m + heights, radii


def object_axis_xy(box: Box, info, transform, heights, radii):
    """Fit the known body to the visible sides of the detection."""
    bounds = np.asarray(box.bounds)
    visible = np.asarray(box.visible_sides)
    if not np.isfinite(bounds).all() or bounds.min() < -.001 or bounds.max() > 1.001:
        return None
    if visible.sum() < 3:
        return None
    k = np.asarray(info.k, dtype=float).reshape(3, 3)
    t, q = transform.translation, transform.rotation
    origin = np.array([t.x, t.y, t.z])
    quaternion = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(k).all() or not np.isfinite(np.r_[origin, quaternion]).all():
        return None
    if min(k[0, 0], k[1, 1], info.width, info.height, box.width, box.height) <= 0 or origin[2] <= heights[-1]:
        return None
    if np.linalg.norm(quaternion) < 1e-6:
        return None

    low, high = bounds.reshape(2, 2) * [info.width, info.height]
    # Each plane faces into the box. Its nearest point on a horizontal body
    # cross-section is one radius away from the object axis along the normal.
    planes = np.vstack((k[:2] - low[:, None] * k[2], high[:, None] * k[2] - k[:2]))
    normals = Rotation.from_quat(quaternion).apply(planes[visible])
    radial = np.linalg.norm(normals[:, :2], axis=1)
    if np.min(radial) <= 1e-6:
        return None
    shell = (normals[:, 2, None] * heights - radial[:, None] * radii).min(axis=1)
    axes = normals[:, :2] / radial[:, None]
    offsets = (normals @ origin - shell) / radial
    xy, _, rank, _ = np.linalg.lstsq(axes, offsets, rcond=None)
    # Reject detections whose measured sides disagree with the known body size.
    if rank == 2 and np.max(np.abs(axes @ xy - offsets)) <= .012:
        return xy
    return None


def object_world_xy(box, info, transform, z_offset=0., *, plane_z):
    """Intersect the detected object's optical ray with a world-height plane."""
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    origin = transform.translation
    height = origin.z + z_offset - plane_z
    if not np.isfinite([fx, fy, cx, cy, height, origin.x, origin.y]).all():
        return None
    if min(fx, fy, info.width, info.height, height) <= 0:
        return None
    q = transform.rotation
    quaternion = [q.x, q.y, q.z, q.w]
    if not np.isfinite(quaternion).all() or np.linalg.norm(quaternion) < 1e-6:
        return None
    ray = Rotation.from_quat(quaternion).apply([
        (box.cx * info.width - cx) / fx, (box.cy * info.height - cy) / fy, 1.])
    if not np.isfinite(ray).all() or ray[2] >= -.1:
        return None
    return np.array([origin.x, origin.y]) - height / ray[2] * ray[:2]


def view_offset(actual, info, transform, target_height, plane_z):
    """Marker minus image-centre footprint after moving to a commanded height."""
    footprint = object_world_xy(SimpleNamespace(cx=.5, cy=.5), info, transform,
                                target_height - actual[2], plane_z=plane_z)
    return None if footprint is None else actual[:2] - footprint
