"""Table coverage and confirmation views for a calibrated wrist camera."""

from types import SimpleNamespace

import numpy as np

from .config import Workspace, object_catalog
from .vision import object_world_xy, view_offset


class Survey:
    def __init__(self, plane_z, workspace=None):
        self.ws = workspace or Workspace(**object_catalog()["workspace"])
        self.plane_z = plane_z
        # Seed the survey before the first calibrated camera frame.
        signs = np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])
        lens_xy = np.asarray(self.ws.center_xy_m) + signs * [.0985, .105]
        marker_xy = lens_xy + [.058, 0.]  # The wrist camera sits behind the fingers.
        self.waypoints = np.column_stack((marker_xy, np.full(4, self.ws.survey_z_m)))
        self.intrinsics = None
        self.index = None
        self.direction = 1
        self.lift_xy = None
        self.waypoint_key = None
        self.stall_since = None
        self.best_distance = np.inf

    def calibrate(self, actual, info, transform):
        """Keep the plate covered when a preset changes the optical tilt or field of view."""
        # The follower keeps a fixed wrist orientation. Recomputing on each image
        # can restart the scan whenever small pose errors change the grid size.
        key = (info.width, info.height, tuple(info.k))
        if self.intrinsics == key:
            return
        views = []
        for height in (self.ws.survey_z_m, self.ws.verify_z_m, max(.20, self.ws.transit_z_m)):
            offset = view_offset(actual, info, transform, height, self.plane_z)
            corners = [object_world_xy(SimpleNamespace(cx=x, cy=y), info, transform,
                                       height - actual[2], plane_z=self.plane_z)
                       for x, y in [(0, 0), (1, 0), (1, 1), (0, 1)]]
            if offset is None or any(corner is None for corner in corners):
                return
            vertices = np.array(corners) - (actual[:2] - offset)
            half = np.minimum(vertices.max(axis=0), -vertices.min(axis=0))
            edges = np.roll(vertices, -1, axis=0) - vertices
            normals = np.column_stack((-edges[:, 1], edges[:, 0]))
            # Inscribe a world-aligned rectangle in the projected quadrilateral.
            half *= min(1., np.min(np.abs(np.sum(normals * vertices, axis=1)) / (np.abs(normals) @ half))) * .98
            if not np.isfinite(half).all() or np.min(half) < .01:
                return
            count = np.maximum(2, np.ceil(self.ws.half_size_m / half).astype(int))
            span = np.minimum(np.maximum([.0985, .105], self.ws.half_size_m - half), half * (count - 1))
            xs, ys = [np.linspace(-span[i], span[i], count[i]) for i in range(2)]
            centers = np.array([[x, y] for i, y in enumerate(ys) for x in (xs[::-1] if i % 2 == 0 else xs)])
            targets = np.asarray(self.ws.center_xy_m) + centers + offset
            bounded = np.array([self.ws.bound(point) for point in targets])
            views.append(np.column_stack((bounded, np.full(len(targets), height))))
            if np.allclose(bounded, targets):
                break  # Add the lower pass only when the high views exceed arm reach.
        waypoints = np.vstack(views)
        # Several views may clamp to the same point at a workspace boundary.
        _, indices = np.unique(waypoints.round(4), axis=0, return_index=True)
        self.waypoints = waypoints[np.sort(indices)]
        self.intrinsics = key
        self.index = None

    def stalled(self, key, distance, stamp):
        if stamp is None:
            return False
        if (key != self.waypoint_key or self.stall_since is None or stamp < self.stall_since
                or distance < self.best_distance - .003):
            self.waypoint_key, self.best_distance, self.stall_since = key, distance, stamp
        return stamp - self.stall_since > 1.2

    def goal(self, actual, stamp=None):
        """Visit every view; resume the scan if the arm cannot reach one."""
        if actual[2] < .25 and (self.index is None or self.waypoints[self.index, 2] >= .25):
            if self.lift_xy is None:
                self.lift_xy = actual[:2].copy()
            # Anchor XY while retracting so joint-limit deflection cannot accumulate.
            if self.waypoint_key == "recover" or (actual[2] > .13 and
                    self.stalled("lift", self.ws.survey_z_m - actual[2], stamp)):
                self.waypoint_key = "recover"
                return np.r_[np.asarray(self.ws.center_xy_m), self.ws.verify_z_m]
            return np.r_[self.lift_xy, self.ws.survey_z_m]
        self.lift_xy = None
        if self.index is None:
            self.index = int(np.argmax(np.linalg.norm(self.waypoints[:, :2] - actual[:2], axis=1)))
            self.direction = 1 if self.index % 2 == 0 else -1
        else:
            distance = np.linalg.norm(self.waypoints[self.index] - actual)
            if distance < .009 or self.stalled(self.index, distance, stamp):
                self.index = (self.index + self.direction) % len(self.waypoints)
        return self.waypoints[self.index].copy()


def verification_view(actual, info, transform, xy, plane_z, workspace=None):
    """Keep the widest view that can still centre the target near a reach limit."""
    ws = workspace or Workspace(**object_catalog()["workspace"])
    # A tilted wrist camera shifts the image centre with height. Jumping straight
    # to the lowest view can crop a tall object even when the box looks complete.
    floor = min(ws.verify_z_m, max(.20, ws.transit_z_m, ws.hover_z_m))
    for height in np.linspace(ws.verify_z_m, floor, 9):
        offset = view_offset(actual, info, transform, height, plane_z)
        if xy is None or offset is None or np.linalg.norm(ws.bound(xy + offset) - xy - offset) <= .01:
            break
    return offset, height
