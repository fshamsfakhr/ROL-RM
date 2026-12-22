"""Top-down, parallel-jaw grasp synthesis using local geometry in metres."""

import numpy as np

# FR3 fingers open to 80 mm. Keep the contact centre clear of the table.
MAX_WIDTH = .077
MIN_HEIGHT = .011


def ring_grasp(levels, radii):
    """Find the highest opposing side walls with space for both finger pads."""
    height = levels[-1]
    inset = min(.012, max(.009, radii.max() * .31))
    for z in np.arange(height - inset, MIN_HEIGHT, -.001):
        # Avoid thin tips, steep tapers and wider overhangs blocking the approach.
        width = 2 * np.interp(z, levels, radii)
        if not max(.012, .8 * radii.max()) <= width <= MAX_WIDTH:
            continue
        if 2 * radii[levels >= z].max() > MAX_WIDTH:
            continue
        lower, upper = np.interp([z - .003, z + .005], levels, radii)
        if abs(upper - lower) <= .004:
            return float(z)
    return None


def body_grasp(points):
    """Sweep parallel pads across the body and rank opposite, locally flat contacts."""
    # Only the top of a tall shape can fit under the FR3 palm (37 mm from TCP).
    top = points[:, 2].max()
    if top > .037:
        points = points[points[:, 2] >= top - .032]
    best, grasp = np.inf, (None, [0., 0.], None)
    center = points[:, :2].mean(axis=0)
    x, y = (points[:, :2] - center).T
    for angle in np.arange(-90, 90, 5):
        yaw = np.deg2rad(angle)
        axis = np.array([np.cos(yaw), np.sin(yaw)])
        tangent = np.array([-axis[1], axis[0]])
        across = x * axis[0] + y * axis[1]
        along = x * tangent[0] + y * tangent[1]
        for shift in (0., -.012, .012, -.024, .024):
            # Probe the middle and both ends of the pad for opposing contacts.
            contact = _contacts(across, along - shift, points[:, 2])
            if contact is None:
                continue
            middle, z, uneven = contact
            score = uneven + .25 * np.hypot(shift, middle) - .25 * z
            if score < best:
                offset = center + middle * axis + shift * tangent
                best, grasp = score, (float(z), offset.tolist(), float(yaw))
    return grasp


def _contacts(across, along, height):
    region = np.abs(along) < .010
    x, y, z = across[region], along[region], height[region]
    if len(x) < 30 or not .012 < np.ptp(x) < MAX_WIDTH:
        return None
    left, right = x.min(), x.max()
    midpoint = (left + right) / 2
    # Estimate the height of near-vertical surfaces on both sides of this section.
    sides = [z[x < left + .002], z[x > right - .002]]
    heights = [np.median(side) for side in sides]
    # On parallel walls place the pads near the top. On curved surfaces stay near the equator.
    grip = max(np.mean(heights), min(side.max() for side in sides) - .010)
    if grip < MIN_HEIGHT or abs(heights[0] - heights[1]) > .008:
        return None
    sections = []
    for band in (-.006, 0., .006):
        strip = x[(np.abs(y - band) < .003) & (np.abs(z - grip) < .005)]
        if len(strip) < 4 or strip.min() > left + .004 or strip.max() < right - .004:
            return None
        sections.append([strip.min(), strip.max()])
    slope = np.ptp(sections, axis=0).max()
    if slope > .005:
        return None
    return midpoint, grip, slope + abs(heights[0] - heights[1])
