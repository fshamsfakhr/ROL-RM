"""Draw live world-space RGB estimates only in the interactive Kit viewport."""

from itertools import product
import time

import numpy as np

from ..control import rotation


def box_matrix(box):
    """Map a centred unit cube into world metres, using Kit's row-vector convention."""
    p, q, size = box.center.position, box.center.orientation, box.size
    dimensions = np.array([size.x, size.y, size.z])
    quat = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite([p.x, p.y, p.z, *quat, *dimensions]).all() or min(dimensions) <= 0:
        return None
    norm = np.linalg.norm(quat)
    if abs(norm - 1.) > .001:
        return None
    matrix = np.eye(4)
    matrix[:3, :3] = dimensions[:, None] * rotation(quat / norm).T
    matrix[3, :3] = [p.x, p.y, p.z]
    return matrix


class EstimateOverlay:
    def __init__(self, node):
        from vision_msgs.msg import BoundingBox3DArray

        self.node = node
        self.window = self.view = self.cube = None
        self.message = None
        self.last = 0.
        self.subscription = node.create_subscription(
            BoundingBox3DArray, "/object_tracking/boxes_3d", self.receive, 1)

    def receive(self, message):
        if message.header.frame_id != "world":
            return
        self.message = message
        self.last = time.monotonic()

    def _attach(self, window):
        from omni.ui import color as cl, scene as sc

        self.window = window
        with window.get_frame("rol_rm.estimate"):
            self.view = sc.SceneView(aspect_ratio_policy=sc.AspectRatioPolicy.STRETCH, child_windows_input=False)
            with self.view.scene:
                self.cube = sc.Transform(visible=False)
                corners = list(product((-.5, .5), repeat=3))
                with self.cube:
                    # Each bit flips one coordinate. Draw each edge once per stroke.
                    for color, width in (("#083540", 3.), ("#22FFD2", 1.6)):
                        for i, point in enumerate(corners):
                            for bit in (1, 2, 4):
                                if (i & bit) == 0:
                                    sc.Line(point, corners[i | bit], color=cl(color), thickness=width)
                    sc.Points([[0, 0, 0]], colors=[cl("#083540")], sizes=[7])
                    sc.Points([[0, 0, 0]], colors=[cl("#FFFFFF")], sizes=[4])
            window.viewport_api.add_scene_view(self.view)

    def update(self):
        message, self.message = self.message, None
        if message is None:
            if self.cube is not None and self.cube.visible and time.monotonic() - self.last > .75:
                self.cube.visible = False
            return
        matrix = box_matrix(message.boxes[0]) if message.boxes else None
        if matrix is None:
            if self.cube is not None:
                self.cube.visible = False
            return
        from omni.kit.viewport.utility import get_active_viewport_window
        from omni.ui import scene as sc

        window = get_active_viewport_window()
        if window is not self.window:
            self._detach()
            if window is not None:
                self._attach(window)
        if self.cube is not None:
            self.cube.transform = sc.Matrix44(*matrix.ravel())
            self.cube.visible = True

    def _detach(self):
        try:
            if self.view is not None:
                self.view.scene.clear()
                if self.window.viewport_api:
                    self.window.viewport_api.remove_scene_view(self.view)
                self.view.destroy()
        except (ReferenceError, RuntimeError):
            pass  # Kit may already have destroyed this viewport.
        self.window = self.view = self.cube = None

    def close(self):
        self.node.destroy_subscription(self.subscription)
        self._detach()
