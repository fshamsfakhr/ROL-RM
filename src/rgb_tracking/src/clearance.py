"""Reject a visible neighbour in the open finger path before descent."""

import numpy as np
from scipy.spatial.transform import Rotation

from .pickup import pick_contact
from .prompts import phrase


def _samples(target, xyz, yaw, home):
    center = pick_contact(target, xyz, yaw)
    if target.grasp_yaw_rad is None:
        axis = Rotation.from_quat(home).apply([0., 1., 0.])[:2]
    else:
        angle = yaw + target.grasp_yaw_rad
        axis = np.array([np.cos(angle), np.sin(angle)])
    tangent = np.array([-axis[1], axis[0]])
    # FR3 pads span about 20 mm across the tangent, outside the 80 mm opening.
    pads = np.array([side * .045 * axis + offset * tangent
                     for side in (-1., 1.) for offset in (-.008, 0., .008)])
    top = target.plate_top_z_m + target.height_m
    return np.array([[*xy, z] for z in [center[2], top] for xy in center[:2] + pads])


def _blocked(points, neighbors, info, transform):
    t, q = transform.translation, transform.rotation
    optical = Rotation.from_quat([q.x, q.y, q.z, q.w]).inv().apply(points - [t.x, t.y, t.z])
    pixels = optical @ np.asarray(info.k).reshape(3, 3).T
    u, v = np.rint(pixels[:, :2] / np.maximum(pixels[:, 2:], 1e-6)).astype(int).T
    for box in neighbors:
        if box.score < .5:
            continue
        left, top, right, bottom = np.asarray(box.bounds) * [info.width, info.height, info.width, info.height]
        inside = (u > left) & (u < right) & (v > top) & (v < bottom)
        if box.mask is not None:
            inside &= box.mask[v.clip(0, info.height-1), u.clip(0, info.width-1)] > 0
        if inside.sum() >= 2:
            return True
    return False


def _in_reach(box, target, profiles):
    # Ignore image overlaps below the lowest pad during a top-down approach.
    # Unknown labels and ambiguous classes keep the conservative overlap check.
    below = target.grasp_height_m - .016
    matches = [p.height_m for p in profiles.values() if any(
        phrase(c) == phrase(box.label) for c in p.detector_classes)]
    return not matches or max(matches) >= below


def check_clearance(job, node, image, selected, boxes, xyz):
    if not job.handle.request.pick or not selected.fully_visible or node.marker is None:
        return
    others = node.detector.neighbors + [b for b in boxes if b.track_id != selected.track_id]
    others = [box for box in others if _in_reach(box, job.target, node.profiles)]
    transform = node.camera.transform_for(image, exact=True)
    points = _samples(job.target, xyz, job.yaw, node.home)
    blocked = bool(others and transform and _blocked(points, others, node.camera.info, transform))
    job.blocked = getattr(job, "blocked", 0) + 1 if blocked else 0
    if job.blocked >= 3:
        raise RuntimeError("Another detection overlaps the finger path. Separate the objects and retry.")
