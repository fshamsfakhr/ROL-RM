"""Infer an upright profile or request silhouette fitting from local mesh samples."""

import numpy as np

from .grasps import body_grasp, ring_grasp


def _envelope(points, center, levels, sectors=48):
    """Outermost surface sample in each azimuth sector of each horizontal slice."""
    x, y = (points[:, :2] - center).T
    azimuth = np.rint(np.arctan2(y, x) * sectors / (2 * np.pi)).astype(int) % sectors
    layer = np.rint(points[:, 2] * (len(levels) - 1) / levels[-1]).astype(int)
    shell = np.zeros((len(levels), sectors))
    np.maximum.at(shell, (layer, azimuth), np.hypot(x, y))
    return shell


def _axis(points, levels):
    """Align opposing radii. Robust fitting ignores local protrusions such as handles."""
    theta = np.arange(24) * np.pi / 24
    directions = np.column_stack((np.cos(theta), np.sin(theta)))
    center = np.zeros(2)
    for _ in range(4):
        left, right = np.hsplit(_envelope(points, center, levels), 2)
        rows, cols = np.nonzero((left > 0) & (right > 0))
        if len(rows) < len(levels) * 6:
            return None
        delta = (left[rows, cols] - right[rows, cols]) / 2
        axes = directions[cols]
        step = np.linalg.lstsq(axes, delta, rcond=None)[0]
        residual = np.abs(axes @ step - delta)
        valid = residual <= max(.0004, 2 * np.median(residual))
        step = np.linalg.lstsq(axes[valid], delta[valid], rcond=None)[0]
        center += step
        if np.linalg.norm(step) < .00005:
            break
    return center


def _rings(points, levels):
    axis = _axis(points, levels)
    if axis is None:
        return None
    shell = _envelope(points, axis, levels)
    radii = np.median(shell, axis=1)
    # A round body needs broad angular support for most of its height.
    matched = np.abs(shell - radii[:, None]) < np.maximum(.001, .065 * radii[:, None])
    supported = (radii > 0.) & (matched.mean(axis=1) > .7)
    if np.mean(supported) < .55:
        return None
    # Narrow protrusions can occupy fewer than half the sectors near the ends.
    radii = np.where(radii > 0., radii, np.max(shell, axis=1))
    return axis, radii


def analyse(points):
    """Return JSON-compatible settings. Coordinates are in metres with the base at Z=0."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 100 or not np.isfinite(points).all():
        raise ValueError("Expected dense, finite XYZ mesh surface samples.")
    height = float(points[:, 2].max())
    if np.any(np.ptp(points, axis=0) < .001) or abs(points[:, 2].min()) > 1e-5:
        raise ValueError("Expected a solid model resting on Z=0.")
    levels = np.linspace(0., height, 49)
    rings = _rings(points, levels)
    offset, yaw, tracking = [0., 0.], None, height / 2
    if rings is not None:
        axis, radii = rings
        grip = ring_grasp(levels, radii)
        if radii[-2] >= .9 * radii.max():
            tracking = height
    else:
        axis = np.zeros(2)
        grip, offset, yaw = body_grasp(points)
        levels = np.array([0., height])
        radii = np.full(2, np.linalg.norm(points[:, :2], axis=1).max())
    return dict(height_m=height, tracking_height_m=tracking, asymmetric=rings is None,
                profile_m=np.column_stack((levels, radii)).tolist(),
                box_center_to_axis_m=[*axis.tolist(), 0.], grasp_height_m=grip,
                grasp_offset_m=offset, grasp_yaw_rad=yaw)
