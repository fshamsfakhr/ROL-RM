"""Manage the lifetime of the controller and its anonymous USD layer."""

import asyncio
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from ..constants import ARM_CONTROLLERS
from ..control import CartesianImpedanceController
from .manager import start_controllers
from .robot import configure_robot, ensure_clock


class ControllerSession:
    """One Isaac scene, including subsequent Stop/Play restarts."""

    def __init__(self, settings):
        self.settings = settings
        self.robot_path = settings["robot_prim_path"]
        self.stage = self.task = self.cartesian = None
        self.layer = self.export = None
        self.configured = False

    def start(self, stage, after_attach=None):
        if self.task is not None and not self.task.done():
            if stage == self.stage and not self.task.cancelling():
                return self.task
            raise RuntimeError("A controller is still starting on a different stage")
        self.task = asyncio.ensure_future(self._attach(stage, after_attach))
        return self.task

    def on_stop(self):
        if self.cartesian is not None:
            self.cartesian.close()
            self.cartesian = None

    def _release(self):
        self.on_stop()
        if self.layer and self.stage:
            paths = self.stage.GetSessionLayer().subLayerPaths
            if self.layer.identifier in paths:
                paths.remove(self.layer.identifier)
        self.layer = self.stage = None
        if self.export is not None:
            self.export.cleanup()
            self.export = None
        self.configured = False

    def stop(self, stage):
        import omni.timeline
        import omni.usd

        if self.task and not self.task.done() and self.task is not asyncio.current_task(loop=self.task.get_loop()):
            self.task.cancel()
        if stage == self.stage and stage == omni.usd.get_context().get_stage():
            self.on_stop()
            omni.timeline.get_timeline_interface().stop()
            if self.configured:
                from isaacsim.ros2.control import Ros2ControlManager
                Ros2ControlManager.teardown(self.robot_path)
        self._release()

    async def _attach(self, stage, after_attach):
        import omni.kit.app
        import omni.timeline
        import omni.usd
        from pxr import Sdf, Usd, UsdGeom

        app = omni.kit.app.get_app()

        async def update():
            await app.next_update_async()
            if omni.usd.get_context().get_stage() != stage:
                raise RuntimeError("FR3 startup interrupted by a scene change")

        if not stage or not stage.GetPrimAtPath(self.robot_path).IsValid():
            raise ValueError(f"No robot at {self.robot_path}")
        if not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0):
            raise ValueError("This controller requires a stage with metersPerUnit=1")
        self.on_stop()
        omni.timeline.get_timeline_interface().stop()
        await update()
        self._release()
        manager = app.get_extension_manager()
        for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge", "isaacsim.ros2.control"):
            if not manager.set_extension_enabled_immediate(ext, True):
                raise RuntimeError(f"Could not enable {ext}")
        await update()
        from isaacsim.core.simulation_manager import SimulationManager

        self.stage = stage
        physics = self.settings["physics"]
        try:
            self.layer = Sdf.Layer.CreateAnonymous("fr3_control")
            stage.GetSessionLayer().subLayerPaths.insert(0, self.layer.identifier)
            # Published robot_description references these meshes throughout the session.
            self.export = TemporaryDirectory(prefix="fr3_model_")
            directory = Path(self.export.name)
            with Usd.EditContext(stage, self.layer):
                bodies = configure_robot(stage, self.settings, directory / "controllers.yaml")
                ensure_clock(stage)
                SimulationManager.setup_simulation(dt=physics["time_step"], device=physics["device"])
            await start_controllers(stage, self.settings, directory)
            self.configured = True
            with Usd.EditContext(stage, self.layer):
                for body in bodies:
                    body.GetDisableGravityAttr().Set(False)
            stage_id = omni.usd.get_context().get_stage_id()
            self.cartesian = CartesianImpedanceController(self.robot_path, stage_id, self.settings)
            active = self.settings["startup"]["active_controllers"]
            mode = next(key for key, name in ARM_CONTROLLERS.items() if name in active)
            print(f"FR3 READY: {self.robot_path}, arm {mode} control, "
                  f"gripper position control, {1000 * physics['time_step']:g} ms physics.", flush=True)
            if after_attach is not None:
                await after_attach(stage, self.cartesian)
        except BaseException:
            self.stop(stage)
            raise
