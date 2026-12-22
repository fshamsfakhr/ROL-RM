"""Keep the tool vertical and bound commanded rotations for Cartesian impedance."""

import math

import numpy as np

from ..control import normalize_quaternion, rotation
from .target import TOOL_OFFSET, bounded_position


def bounded_rotation(current, target):
    """Limit the equilibrium to 30 degrees ahead of the TCP (servo limit is 60)."""
    current = normalize_quaternion(current)
    dot = current @ target
    if dot < 0.:
        target, dot = -target, -dot
    if dot >= math.cos(math.pi / 12):
        return target
    direction = normalize_quaternion(target - dot * current)
    return current * math.cos(math.pi / 12) + direction * math.sin(math.pi / 12)


class Wrist:
    def __init__(self, pose):
        self.orientation = normalize_quaternion(pose[3:])

    @property
    def offset(self):
        return rotation(self.orientation) @ TOOL_OFFSET

    def heading(self, q):
        """Keep legacy position-only commands. Accept only downward yaw rotations."""
        if not np.isfinite(q).all():
            return False
        if not np.any(q[:3]) and q[3] in (0., 1., -1.):
            return True
        if abs(np.linalg.norm(q) - 1) > .01 or np.linalg.norm(q[2:]) > .03:
            return False
        self.orientation = normalize_quaternion([q[0], q[1], 0., 0.])
        return True

    def command(self, pose, current, target):
        p, q = pose.position, pose.orientation
        p.x, p.y, p.z = map(float, bounded_position(current[:3], target - self.offset))
        q.x, q.y, q.z, q.w = map(float, bounded_rotation(current[3:], self.orientation))
