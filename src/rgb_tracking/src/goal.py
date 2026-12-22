"""A single action's observations. Only profiled targets yield metric positions."""

import time

import numpy as np
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.task import Future
from vision_msgs.msg import Detection2DArray

from .action import ObjectTracking
from .motion import ObjectApproach
from .pickup import position
from .clearance import check_clearance
from .preview import draw_box, draw_positions, observe_2d
from .survey import verification_view
from .estimation import PositionFilter
from .vision import POSITION_TTL_S, object_world_xy, seconds


class Goal:
    def __init__(self, handle, target, timeout, workspace=None, confidence=.30):
        self.handle, self.target = handle, target
        self.name = target.name if target else handle.request.object.strip()
        self.done = Future()
        self.stage("waiting", timeout)
        self.contact = self.move = self.request = None
        self.last_command = self.feedback_at = 0.
        self.track_id, self.streak = None, 0
        self.detections = Detection2DArray()
        self.message = PointStamped()
        self.estimate = None
        if target:
            self.approach = ObjectApproach(target.tracking_plane_z, workspace.for_target(target), confidence)
            self.filter = PositionFilter(target, self.approach.ws)
            self.mean, self.samples = np.zeros(3), 0

    def stage(self, phase, timeout):
        self.phase, self.deadline = phase, time.monotonic() + timeout

    def feedback(self, now):
        if not self.done.done() and now >= self.feedback_at:
            stage = self.approach.mode if self.phase == "tracking" else self.phase
            self.handle.publish_feedback(ObjectTracking.Feedback(stage=stage, position=self.message))
            self.feedback_at = now + .5

    def observe(self, node, message):
        frame, boxes, detections = node.detect(message)
        box = max(boxes, key=lambda b: (b.track_id == self.track_id, b.score), default=None)
        current = box.track_id if box else None
        self.streak = self.streak + 1 if current == self.track_id else 1
        self.track_id = current
        if not self.target:
            return observe_2d(self, node, frame, box, detections)
        stamp = seconds(message.header)
        control = self.approach
        if control.stamp is not None and stamp < control.stamp - .5:
            node.camera.tf.clear()
            control = self.approach = ObjectApproach(self.target.tracking_plane_z, control.ws, node.confidence)
            self.reset()
        max_age = POSITION_TTL_S if control.full_hits >= 3 else .5
        if self.estimate and stamp - self.estimate[0] > max_age:
            self.reset()  # Lost track or stale geometry estimate. Resume the survey.
        xyz = self.filter.measure(node.camera, message, stamp, box, frame)
        if xyz is not None and (control.full_hits < 3 or box.fully_visible):
            if control.full_hits >= 3 and np.linalg.norm(xyz[:2] - control.xy) > .035:
                self.reset()  # A new object or a moved target needs a fresh approach.
            self.detections = detections
            self.publish(node, message, stamp, xyz)
            check_clearance(self, node, message, box, boxes, xyz)
        if node.window:
            frame = draw_box(frame, box, label=self.name, min_label_y=46)
            truth = node.reference.recent_center(stamp, self.target)
            node.window.show(draw_positions(frame, xyz, self.mean if self.samples else None, truth))

        self.guide(node, message, stamp, box, xyz)

    def guide(self, node, message, stamp, box, xyz):
        control = self.approach
        if not node.ready() or control.stamp == stamp:
            return
        if any(abs(stamp - seconds(m.header)) > .15 for m in (node.marker, node.tcp)):
            return
        transform = node.camera.transform_for(message)
        if transform is None:
            return
        plane = self.target.tracking_plane_z
        xy = xyz[:2] if xyz is not None else None
        if xy is None and box is not None and control.full_hits < 3:
            xy = object_world_xy(box, node.camera.info, transform, plane_z=plane)
        offset, height = None, None
        if control.full_hits < 3:
            control.survey.calibrate(node.actual, node.camera.info, transform)
            candidate = control.xy if control.xy is not None else xy
            offset, height = verification_view(node.actual, node.camera.info, transform, candidate, plane, control.ws)
        tcp_offset = node.actual[:2] - position(node.tcp.pose)[:2]
        node.send(control.step(stamp, node.actual, position(node.marker.pose), box, xy,
                               offset, tcp_offset, height, xyz is not None))

    def reset(self):
        self.approach.forget()
        self.filter.hits.clear()
        self.estimate, self.samples = None, 0
        self.detections = Detection2DArray()
        self.message = PointStamped()

    def publish(self, node, message, stamp, xyz):
        self.estimate, self.yaw = (stamp, xyz), self.filter.yaw
        self.samples += 1
        self.mean += (xyz - self.mean) / self.samples
        self.approach.refine_center(xyz[:2])
        self.message.header.stamp, self.message.header.frame_id = message.header.stamp, node.world
        p = self.message.point
        p.x, p.y, p.z = map(float, xyz)
        node.positions[self.name].publish(self.message)
        if self.target.asymmetric:
            pose = PoseStamped(header=self.message.header)
            pose.pose.position = p
            q = pose.pose.orientation
            q.z, q.w = map(float, (np.sin(self.yaw / 2), np.cos(self.yaw / 2)))
            node.poses[self.name].publish(pose)
