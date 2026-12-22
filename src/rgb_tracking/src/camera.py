"""Timestamped camera calibration and optional simulation reference for the preview."""

import json

import numpy as np
from geometry_msgs.msg import PoseArray
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .tracker import SENSOR_QOS
from .vision import seconds


class Camera:
    def __init__(self, node, camera_info_topic, world_frame):
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.world_frame = world_frame
        self.info = None
        node.create_subscription(CameraInfo, camera_info_topic, self.on_info, SENSOR_QOS)

    def on_info(self, msg):
        self.info = msg

    def transform_for(self, msg, *, exact=False):
        if self.info is None or (msg.width, msg.height) != (self.info.width, self.info.height):
            return None
        if exact and self.info.header.frame_id != msg.header.frame_id:
            return None
        when = Time.from_msg(msg.header.stamp)
        try:
            if not exact and not self.tf.can_transform(self.world_frame, msg.header.frame_id, when):
                when = Time()  # The current render's TF can arrive just after its image.
            tf = self.tf.lookup_transform(self.world_frame, msg.header.frame_id, when)
        except TransformException:
            return None
        if tf.header.stamp == msg.header.stamp or (
                not exact and abs(seconds(tf.header) - seconds(msg.header)) <= .10):
            return tf.transform
        return None


class ObjectGroundTruth:
    """Provide a display-only reference from Isaac's latest named object boxes."""

    def __init__(self, node, *, world_frame="world"):
        self.world_frame = world_frame
        self.names = []
        self.boxes = None
        node.create_subscription(String, "/fr3/object_names", self.on_names, 10)
        node.create_subscription(PoseArray, "/fr3/object_box_poses", self.on_boxes, 1)

    def on_names(self, msg):
        try:
            names = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(names, list) and all(isinstance(name, str) for name in names) and names != self.names:
            self.names, self.boxes = names, None

    def on_boxes(self, msg):
        if msg.header.frame_id == self.world_frame and len(msg.poses) == len(self.names):
            self.boxes = msg

    def recent_center(self, stamp, target):
        if self.boxes is None or self.names.count(target.name) != 1:
            return None
        if abs(seconds(self.boxes.header) - stamp) > .5:
            return None
        pose = self.boxes.poses[self.names.index(target.name)]
        p, q = pose.position, pose.orientation
        position, quaternion = np.array([p.x, p.y, p.z]), [q.x, q.y, q.z, q.w]
        if not np.isfinite([*position, *quaternion]).all() or np.linalg.norm(quaternion) < 1e-9:
            return None
        return position + Rotation.from_quat(quaternion).apply(target.box_center_to_axis_m)
