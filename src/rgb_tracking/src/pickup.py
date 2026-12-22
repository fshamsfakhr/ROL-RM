"""Plan a top-down contact, align the tool at hover and check each Cartesian move."""

import numpy as np
from scipy.spatial.transform import Rotation

from .vision import seconds

LIFT_HEIGHT = .100
LIFT_PEAK_SPEED = .17


def orientation(pose):
    q = pose.orientation
    return np.array([q.x, q.y, q.z, q.w])


def marker_position(tcp, offset):
    return position(tcp) + Rotation.from_quat(orientation(tcp)).apply([0., 0., offset])


def position(pose):
    p = pose.position
    return np.array([p.x, p.y, p.z])


def pick_contact(target, center, yaw=0.):
    contact = np.array(center, dtype=float)
    offset = Rotation.from_euler('z', yaw).apply([*target.grasp_offset_m, 0.])
    contact[2] += target.grasp_height_m - target.height_m / 2
    return contact + offset


def wrist_heading(home, heading):
    """FR3 fingers travel along tool Y. Swapping fingers changes yaw by pi."""
    tool = Rotation.from_quat(home)
    x, y, _ = tool.apply([0., 1., 0.])
    angle = (heading - np.arctan2(y, x) + np.pi / 2) % np.pi - np.pi / 2
    return (Rotation.from_euler('z', angle) * tool).as_quat()


def aligned(tcp, quaternion):
    return abs(orientation(tcp.pose) @ quaternion) > np.cos(np.deg2rad(.6))


def start_tracking(arm, job):
    # Clear the tallest object before turning the wrist or crossing the plate.
    at = position(arm.tcp.pose)
    ws = job.approach.ws
    transit = ws.transit_z_m + ws.marker_offset_m
    if at[2] < transit - .005:
        arm.move(job, "retracting", np.r_[at[:2], transit], LIFT_PEAK_SPEED)
    elif not aligned(arm.tcp, arm.home):
        arm.move(job, "orienting", at, quaternion=arm.home)
    else:
        job.stage("tracking", arm.timeout)


def start_pick(arm, job, center):
    target = job.target
    yaw = job.yaw if target.asymmetric else 0.
    job.contact = pick_contact(target, center, yaw)
    xy = job.contact[:2]
    ws = job.approach.ws
    if not ws.contains(xy) or not np.allclose(ws.bound(xy), xy):
        raise RuntimeError("Grasp point outside the reachable workspace.")
    heading = target.grasp_yaw_rad
    if heading is None and np.linalg.norm(target.grasp_offset_m) < .0005:
        arm.move(job, "descending", job.contact)
        return
    quaternion = arm.home if heading is None else wrist_heading(arm.home, yaw + heading)
    above = np.r_[xy, position(arm.tcp.pose)[2]]
    arm.move(job, "aligning", above, quaternion=quaternion)


def advance_move(arm, job):
    if not arm.ready():
        raise RuntimeError("Lost Cartesian feedback during the pick.")
    command, settled = job.move.step(arm.tcp)
    if command is not None:
        arm.send(command, job.move.quaternion)
    if not settled:
        return
    if job.phase == "retracting":
        start_tracking(arm, job)
    elif job.phase == "orienting":
        job.stage("tracking", arm.timeout)
    elif job.phase == "aligning":
        arm.move(job, "descending", job.contact)
    else:
        job.stage("grasping" if job.phase == "descending" else "verifying", 30.)


class ToolMove:
    """Interpolate TCP translation. The Cartesian controller rate-limits rotation."""

    def __init__(self, tcp, marker, goal, *, offset, peak_speed=.06, quaternion=None):
        self.start = position(tcp.pose)
        self.goal = np.asarray(goal)
        self.quaternion = orientation(marker.pose) if quaternion is None else quaternion
        self.offset = Rotation.from_quat(self.quaternion).apply([0., 0., offset])
        self.started = seconds(tcp.header)
        self.duration = max(.1, 1.5 * np.linalg.norm(self.goal - self.start) / peak_speed)
        self.sent = self.settled = None

    def step(self, tcp):
        """Return a marker position to publish, if due, and whether the move finished."""
        stamp = seconds(tcp.header)
        if stamp < self.started or (self.sent is not None and stamp < self.sent):
            raise RuntimeError("Simulation time reset during the pick.")
        if self.sent is not None and stamp - self.sent < .02:
            return None, False
        self.sent = stamp
        u = min(1., (stamp - self.started) / self.duration)
        target = self.start + (self.goal - self.start) * (u * u * (3. - 2. * u)) + self.offset
        if u < 1. or np.linalg.norm(position(tcp.pose) - self.goal) > .0015 or not aligned(tcp, self.quaternion):
            self.settled = None
            return target, False
        self.settled = stamp if self.settled is None else self.settled
        return target, stamp - self.settled >= .15
