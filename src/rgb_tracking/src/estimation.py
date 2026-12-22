"""Confirm a consistent tabletop pose in consecutive calibrated RGB observations."""
from collections import deque

import numpy as np

from .silhouette import fit_silhouette
from .vision import object_axis_xy, shell_geometry


class PositionFilter:
    def __init__(self, target, workspace):
        self.target = target
        self.shell = shell_geometry(target)
        self.center_z = target.plate_top_z_m + target.height_m / 2
        self.workspace = workspace
        self.hits = deque(maxlen=3)
        self.track_id = None
        self.yaw = 0.

    def measure(self, camera, message, stamp, box, frame):
        if not box or (self.hits and stamp <= self.hits[-1][0]):
            return None
        if self.track_id != box.track_id:
            self.hits.clear()
            self.track_id = box.track_id
        transform = camera.transform_for(message, exact=True)
        if transform is None:
            return None
        if self.target.asymmetric:
            pose = fit_silhouette(self.target.points, box, camera.info, transform,
                                  self.target.plate_top_z_m, frame)
            if pose is None:
                return None
            xy, yaw = pose
            c, s = np.cos(yaw), np.sin(yaw)
            footprint = self.target.points[::16, :2] @ np.array([[c, s], [-s, c]])
            if not self.workspace.contains(xy + footprint):
                return None
        else:
            xy, yaw = object_axis_xy(box, camera.info, transform, *self.shell), 0.
        if xy is None or not self.workspace.contains(xy) or not np.isfinite(yaw):
            return None
        if self.hits and (stamp - self.hits[-1][0] > .50 or any(
                np.linalg.norm(xy - prev) > .020 or np.cos(yaw - angle) < .98
                for _, prev, angle in self.hits)):
            self.hits.clear()
        self.hits.append((stamp, xy, yaw))
        if len(self.hits) < self.hits.maxlen:
            return None
        self.yaw = float(np.angle(np.mean(np.exp(1j * np.array([h[2] for h in self.hits])))))
        return np.r_[np.median([h[1] for h in self.hits], axis=0), self.center_z]
