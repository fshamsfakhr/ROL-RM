"""The invisible, draggable target and the initial measured home motion."""

import os
import subprocess
import sys
import time

import numpy as np

TARGET_PATH = "/World/target"
TOOL_OFFSET = np.array([0., 0., .02])  # Target origin, 2 cm beyond the TCP.


def bounded_position(current, desired, max_step=.12):
    """Keep each command below the Cartesian controller's 15 cm input limit."""
    current, desired = np.asarray(current, dtype=float), np.asarray(desired, dtype=float)
    if current.shape != (3,) or desired.shape != (3,) or not np.isfinite([current, desired]).all():
        raise ValueError("Target and TCP positions must contain three finite values")
    delta = desired - current
    distance = np.linalg.norm(delta)
    return current + delta * min(1., max_step / distance) if distance else current.copy()


async def move_home(stage, entrypoint_path):
    """Run the same monitored joint command as the CLI while Isaac keeps ticking."""
    import omni.kit.app
    import omni.timeline
    import omni.usd

    print("TARGET FOLLOWING: moving to the home pose and opening fingers...", flush=True)
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(filter(None, sys.path)))
    process = subprocess.Popen([
        sys.executable, entrypoint_path, "move", "0", "-.7854", "0", "-2.3562", "0", "1.5708", ".7854",
        "--controller", "position", "--seconds", "3", "--gripper", "open"], env=env)
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    context = omni.usd.get_context()
    try:
        deadline = time.monotonic() + 120
        while process.poll() is None:
            if time.monotonic() > deadline or not timeline.is_playing() or context.get_stage() != stage:
                raise RuntimeError("Target-following homing timed out or was interrupted")
            await app.next_update_async()
        if process.returncode:
            raise RuntimeError("FR3 home command failed. See its error above.")
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


class TargetMarker:
    """Author an Xform with no renderable geometry in its own session layer."""

    def __init__(self, stage, position):
        from pxr import Gf, Sdf, Usd, UsdGeom

        if stage.GetPrimAtPath(TARGET_PATH):
            raise ValueError(f"The scene already contains {TARGET_PATH}")
        self.stage = stage
        self.layer = Sdf.Layer.CreateAnonymous("target_following")
        self.old_edit_target = stage.GetEditTarget()
        stage.GetSessionLayer().subLayerPaths.insert(0, self.layer.identifier)
        with Usd.EditContext(stage, self.layer):
            target = UsdGeom.Xform.Define(stage, TARGET_PATH)
            self.translation = target.AddTranslateOp()
            self.translation.Set(Gf.Vec3d(*position))
            self.prim = target.GetPrim()
        stage.SetEditTarget(self.layer)

    def frame_robot(self, base):
        """Move only the navigation camera, leaving both ROS cameras untouched."""
        from omni.kit.viewport.utility import get_active_viewport
        from omni.kit.viewport.utility.camera_state import ViewportCameraState
        from pxr import Gf, Usd

        viewport = get_active_viewport()
        if viewport is None:
            return
        viewport.camera_path = "/OmniverseKit_Persp"
        if self.stage.GetPrimAtPath(str(viewport.camera_path)):
            eye, look = base + [1.8, 1.8, 1.65], base + [.15, 0., .45]
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                camera = ViewportCameraState(viewport=viewport)
                camera.set_position_world(Gf.Vec3d(*eye), False)
                camera.set_target_world(Gf.Vec3d(*look), True)

    def read(self):
        from pxr import UsdGeom
        return UsdGeom.XformCache().GetLocalToWorldTransform(self.prim).ExtractTranslation()

    def write(self, position):
        from pxr import Gf, Usd
        with Usd.EditContext(self.stage, self.layer):
            self.translation.Set(Gf.Vec3d(*position))
        return self.read()

    def close(self):
        if self.stage and self.stage.GetEditTarget().GetLayer() == self.layer:
            self.stage.SetEditTarget(self.old_edit_target)
        if self.stage:
            paths = self.stage.GetSessionLayer().subLayerPaths
            if self.layer.identifier in paths:
                paths.remove(self.layer.identifier)


def configure_motion(controller, max_speed, max_acceleration):
    from rclpy.parameter import Parameter

    settings = {"max_linear_speed": max_speed, "max_linear_acceleration": max_acceleration,
                "filter_rate": 35., "stiffness": [800., 800., 800., 60., 60., 60.],
                "velocity_feedforward": 1.0}
    result = controller.node.set_parameters_atomically(
        [Parameter(name, value=value) for name, value in settings.items()])
    if not result.successful:
        raise RuntimeError("Target-following controller settings: " + result.reason)
