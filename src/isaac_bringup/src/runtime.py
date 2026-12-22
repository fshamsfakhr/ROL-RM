"""Own the Isaac application, timeline and active controller session."""
from pathlib import Path
import signal
import sys
import time
import traceback

from .config import load_settings, package_root
from .scene.overlay import EstimateOverlay
from .scene.stage import open_scene
from .scene.telemetry import SceneTelemetry
from .startup import ControllerSession, TargetFollower, move_home


class Runtime:
    def __init__(self, args):
        self.settings = load_settings(args.config, args.controller)
        self.args = args
        self.command = str(Path(sys.argv[0]).absolute())
        self.session = ControllerSession(self.settings)
        self.stage = self.follower = self.telemetry = self.subscription = None
        self.overlay = None
        self.restart = self.stopping = False

    def stop(self, *_):
        self.stopping = True

    async def attached(self, stage, controller):
        self.telemetry = SceneTelemetry(stage, controller.node, self.settings["scene_objects"])
        if self.args.controller == "cartesian":
            await move_home(stage, self.command)
            self.follower = TargetFollower(stage, controller, **self.settings["target_following"])
            self.overlay = EstimateOverlay(self.follower.node)

    def detach(self):
        if self.overlay is not None:
            self.overlay.close()
            self.overlay = None
        if self.follower is not None:
            self.follower.close()
            self.follower = None
        self.telemetry = None

    def timeline_event(self, event):
        import omni.timeline

        events = omni.timeline.TimelineEventType
        if event.type == int(events.STOP) and self.session.task.done():
            self.detach()
            self.session.on_stop()
            self.restart = True
        elif event.type == int(events.PLAY) and self.restart:
            self.restart = False
            self.session.start(self.stage, self.attached)

    def loop(self, app):
        import omni.timeline
        import omni.usd

        self.stage = open_scene(app, self.settings, self.args.realsense_camera_pose,
                                package_root(), lambda: self.stopping)
        if self.stage is None:
            return
        context = omni.usd.get_context()
        timeline = omni.timeline.get_timeline_interface()
        self.session.start(self.stage, self.attached)
        self.subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(self.timeline_event)
        ready_at = None
        while app.is_running() and not self.stopping:
            app.update()
            if context.get_stage() != self.stage:
                raise RuntimeError("Scene changed. Relaunch bringup for the new scene.")
            task = self.session.task
            if task.done() and not task.cancelled():
                task.result()  # Surface startup exceptions before Kit's fast shutdown.
                ready_at = ready_at or time.monotonic()
            if self.session.cartesian is not None and timeline.is_playing():
                if self.telemetry:
                    self.telemetry.update()
                if self.follower:
                    self.follower.update()
                    if self.overlay is not None:
                        try:
                            self.overlay.update()
                        except Exception as exc:
                            self.follower.node.get_logger().warning(f"Estimate overlay disabled: {exc}")
                            self.overlay.close()
                            self.overlay = None
            if ready_at and self.args.run_seconds and time.monotonic() - ready_at >= self.args.run_seconds:
                break

    def run(self):
        from isaacsim import SimulationApp

        app = SimulationApp({
            "headless": False,
            "extra_args": ["--/app/asyncRendering=false", "--/app/asyncRenderingLowLatency=false",
                           "--/exts/isaacsim.core.throttling/enable_async=false"],
        })
        handlers = {sig: signal.signal(sig, self.stop) for sig in (signal.SIGINT, signal.SIGTERM)}
        exit_code = 0
        try:
            self.loop(app)
        except BaseException as error:
            exit_code = 130 if isinstance(error, KeyboardInterrupt) else 1
            traceback.print_exc()
            raise
        finally:
            self.subscription = None
            try:
                self.detach()
                if self.stage is not None:
                    self.session.stop(self.stage)
                    if self.session.task and not self.session.task.done():
                        app.update()
            finally:
                app.close(exit_code=exit_code)
                for sig, previous in handlers.items():
                    signal.signal(sig, previous)
