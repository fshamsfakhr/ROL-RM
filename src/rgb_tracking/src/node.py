"""Track YOLO labels in 2D or approach and pick a calibrated tabletop object."""

import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType

from .action import ObjectTracking
from .arm import ArmTracker
from .camera import Camera, ObjectGroundTruth
from .config import load_profiles
from .catalogue import motion_settings
from .goal import Goal


class TrackingNode(ArmTracker):
    def __init__(self):
        super().__init__("object_tracking", topic="/fr3_realsense_camera/color/image_raw", display=True)
        path, overrides = motion_settings(self)
        self.profiles, self.names, self.default, self.workspace = load_profiles(path, overrides, self.get_logger().warning)
        self.timeout = self.parameter("track_timeout_s", 240.)
        if not np.isfinite(self.timeout) or self.timeout <= 0.:
            raise ValueError("track_timeout_s must be finite and greater than zero.")
        self.world = self.parameter("world_frame", "world")
        info = self.parameter("camera_info_topic", "") or self.topic.rpartition("/")[0] + "/camera_info"
        self.job, self.busy = None, False
        if self.profiles:
            self.camera = Camera(self, info, self.world)
            self.reference = ObjectGroundTruth(self, world_frame=self.world) if self.display else None
            self.connect_arm()
        self.action = ActionServer(self, ObjectTracking, "object_tracking", self.execute,
                                   goal_callback=self.accept_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(.03, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.vocabulary = [label for p in self.profiles.values() for label in p.detector_classes]
        self.get_logger().info("Ready for YOLOE prompts. Motion profiles: " + ", ".join(self.profiles))

    def accept_goal(self, request):
        name = self.target_name(request)
        if self.busy or not name:
            return GoalResponse.REJECT
        profile = self.profiles.get(name)
        if request.pick and (profile is None or profile.grasp_height_m is None):
            reason = "No feasible grasp height" if profile else "No motion profile. Check aliases and startup warnings"
            self.get_logger().warning(f"Pick rejected for {name!r}. {reason}.")
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def target_name(self, request):
        name = request.object.strip() or self.default
        return self.names.get(name, name)

    async def execute(self, handle):
        target = self.profiles.get(self.target_name(handle.request))
        self.job = job = Goal(handle, target, 120., self.workspace, self.confidence)
        try:
            self.select(target.detector_classes if target else [job.name], job.name,
                        segment=bool(target and target.asymmetric), vocabulary=self.vocabulary)
            if not target:
                job.stage("tracking_2d", self.timeout)
        except Exception as error:
            self.finish(job, str(error))
        try:
            return await job.done
        finally:
            self.job, self.busy = None, False

    def finish(self, job, message, *, success=False, canceled=False):
        if not success:
            self.halt(job)
        self.close_window()
        if canceled:
            job.handle.canceled()
        elif success:
            job.handle.succeed()
        else:
            job.handle.abort()
        job.done.set_result(ObjectTracking.Result(success=success, message=message, position=job.message,
                            has_position=job.estimate is not None, detections=job.detections))
        (self.get_logger().info if success or canceled else self.get_logger().error)(message)

    def image(self, message):
        job = self.job
        if not job or job.done.done() or job.phase not in ("tracking", "tracking_2d") or job.handle.is_cancel_requested:
            return
        try:
            job.observe(self, message)
        except Exception as error:
            self.finish(job, str(error))

    def tick(self):
        if self.window and not self.window.is_open():
            self.close_window()
        job = self.job
        if job is None or job.done.done():
            return
        now = time.monotonic()
        try:
            if job.handle.is_cancel_requested or job.phase == "manual":
                self.halt(job)
                if job.request is None or job.request.done() or now > job.deadline:
                    canceled = job.handle.is_cancel_requested
                    reason = "Object tracking canceled." if canceled else "Manual target movement took control."
                    self.finish(job, reason, canceled=canceled)
                return
            if now > job.deadline:
                raise RuntimeError(f"Timed out during {job.phase} for {job.name}.")
            if job.target:
                self.advance(job, now)
            job.feedback(now)
        except Exception as error:
            self.finish(job, str(error))

    def destroy_node(self):
        if self.job and not self.job.done.done() and rclpy.ok():
            self.halt(self.job)
        self.action.destroy()
        return super().destroy_node()
