"""Cartesian marker and gripper integration for a calibrated action goal."""

import time

import numpy as np
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from .pickup import (LIFT_HEIGHT, LIFT_PEAK_SPEED, ToolMove, advance_move, marker_position,
                     orientation, position, start_pick, start_tracking)
from .tracker import ImageTracker
from .vision import POSITION_TTL_S, seconds


class ArmTracker(ImageTracker):
    def connect_arm(self):
        self.marker = self.tcp = self.actual = None
        self.last_tcp = 0.
        self.commands = self.create_publisher(PoseStamped, "/target_following/set_target", 1)
        self.create_subscription(PoseStamped, "/target_following/target_pose", self.on_marker, 1)
        self.positions = {k: self.create_publisher(PointStamped, f"/{k}/position", 1) for k in self.profiles}
        self.poses = {k: self.create_publisher(PoseStamped, f"/{k}/pose", 1)
                      for k, profile in self.profiles.items() if profile.asymmetric}
        self.create_subscription(Empty, "/target_following/manual_override", self.on_manual_override, 1)
        self.create_subscription(PoseStamped, "/fr3/cartesian_impedance/current_pose", self.on_tcp, 1)
        self.release = self.create_client(Trigger, "/fr3/release")
        self.grasps = {name: self.create_client(Trigger, f"/fr3/grasp/{name}") for name in self.profiles}

    def on_marker(self, message):
        if self.marker is None:
            self.home = orientation(message.pose)
        self.marker = message

    def on_manual_override(self, _):
        if self.job is not None and self.job.target and not self.job.done.done():
            self.job.last_command, self.job.phase = 0., "manual"  # Respect the operator's new target.

    def on_tcp(self, message):
        self.tcp, self.last_tcp = message, time.monotonic()
        self.actual = marker_position(message.pose, self.workspace.marker_offset_m)

    def ready(self):
        return (self.marker is not None and self.tcp is not None
                and self.marker.header.frame_id == self.tcp.header.frame_id == self.world
                and time.monotonic() - self.last_tcp < .6 and self.commands.get_subscription_count())

    def send(self, xyz, quaternion=None):
        command = PoseStamped(header=self.marker.header)
        p = command.pose.position
        p.x, p.y, p.z = map(float, xyz)
        if quaternion is not None:
            q = command.pose.orientation
            q.x, q.y, q.z, q.w = map(float, quaternion)
        self.commands.publish(command)
        self.job.last_command = time.monotonic()

    def halt(self, job):
        if job.last_command and self.ready():
            self.send(self.actual, orientation(self.tcp.pose))
        job.last_command = 0.
        if job.target:
            job.approach.command = None

    def advance(self, job, now):
        if job.phase == "waiting":
            pick = job.handle.request.pick
            if self.ready() and (not pick or self.grasps[job.name].service_is_ready()):
                if pick:
                    job.stage("opening", 30.)
                else:
                    start_tracking(self, job)
            return
        if job.phase == "tracking":
            self.hover(job, now)
            return
        if job.phase in ("retracting", "orienting", "aligning", "descending", "lifting"):
            advance_move(self, job)
            return

        client = self.release if job.phase == "opening" else self.grasps[job.target.name]
        if job.request is None and client.service_is_ready():
            job.request = client.call_async(Trigger.Request())
            job.deadline = now + 35.
        if job.request is None or not job.request.done():
            return
        reply = job.request.result()
        job.request = None
        if not reply.success:
            raise RuntimeError(reply.message)
        if job.phase == "opening":
            start_tracking(self, job)
        elif job.phase == "grasping":
            self.move(job, "lifting", job.contact + [0., 0., LIFT_HEIGHT], LIFT_PEAK_SPEED)
        else:
            self.finish(job, f"Picked and lifted {job.target.name}.", success=True)

    def move(self, job, phase, goal, speed=.06, quaternion=None):
        if not self.ready():
            raise RuntimeError("Lost Cartesian feedback before starting the pick.")
        job.move = ToolMove(self.tcp, self.marker, goal, peak_speed=speed,
                            offset=job.approach.ws.marker_offset_m, quaternion=quaternion)
        job.stage(phase, 45.)

    def hover(self, job, now):
        if job.last_command and now - job.last_command > .6:
            self.halt(job)
        if job.approach.mode != "hold" or not job.last_command or job.estimate is None:
            return
        stamp, xyz = job.estimate
        now_sim = seconds(self.tcp.header)
        if (not self.ready() or not -.15 <= now_sim - stamp <= POSITION_TTL_S
                or np.linalg.norm(position(self.tcp.pose)[:2] - xyz[:2]) > .003
                or abs(self.actual[2] - job.approach.ws.hover_z_m) > .004):
            return
        if job.handle.request.pick:
            self.close_window()
            start_pick(self, job, xyz)
        else:
            self.finish(job, f"Tracking complete. Hovering above {job.target.name}.", success=True)
