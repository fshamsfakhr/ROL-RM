"""Follow the averaged RGB estimate, then the measured motion of the wrist and fingers."""

import numpy as np
from geometry_msgs.msg import PointStamped, PoseStamped, Vector3
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from vision_msgs.msg import BoundingBox3D, BoundingBox3DArray

from .pickup import orientation, position
from .tracker import SENSOR_QOS
from .vision import seconds


def _box_size(target):
    if target.asymmetric:
        width, depth = np.ptp(target.points[:, :2], axis=0)
    else:
        # A round profile describes the fitted body, excluding handles with unknown yaw.
        width = depth = 2 * target.profile_m[:, 1].max()
    return Vector3(x=float(width), y=float(depth), z=float(target.height_m))


class TrackedPose:
    """One live object, independent of the lifetime of the pickup action."""

    def __init__(self, node):
        self.frame = node.world
        self.sizes = {name: _box_size(target) for name, target in node.profiles.items()}
        self.positions = {k: node.create_publisher(PointStamped, f"/{k}/position", 1) for k in node.profiles}
        self.poses = {k: node.create_publisher(PoseStamped, f"/{k}/pose", 1)
                      for k, profile in node.profiles.items() if profile.asymmetric}
        self.boxes = node.create_publisher(BoundingBox3DArray, "~/boxes_3d", 1)
        node.create_subscription(Empty, "/fr3/grasp_ended", self.release, 1)
        node.create_subscription(JointState, "/fr3/joint_states", self.on_joints, SENSOR_QOS)
        self.name = self.in_tool = self.point = self.last_tcp = self.joints = None

    def on_joints(self, message):
        self.joints = message

    def _finger_midpoint(self, stamp):
        # The FR3 jaws travel in opposite directions along tool Y. Their drives
        # can move unequally under load, shifting the grip relative to the TCP.
        msg = self.joints
        if msg is not None and abs(stamp - seconds(msg.header)) < .05:
            try:
                left = msg.position[msg.name.index("fr3_finger_joint1")]
                right = msg.position[msg.name.index("fr3_finger_joint2")]
                if np.isfinite(left - right):
                    self.shift = (left - right) / 2
            except (ValueError, IndexError):
                pass
        return self.shift

    def observe(self, name, stamp, mean, yaw):
        self.name = name
        self.center = mean.copy()
        self.rotation = Rotation.from_euler("z", yaw)
        return self._publish(stamp, self.center, self.rotation)

    def attach(self, tcp):
        """Capture the offset once, after the gripper confirms bilateral contact."""
        if self.name is None or tcp.header.frame_id != self.frame:
            raise RuntimeError("Missing world pose at grasp confirmation.")
        self.shift = 0.
        inverse = Rotation.from_quat(orientation(tcp.pose)).inv()
        self.in_tool = inverse.apply(self.center - position(tcp.pose)), inverse * self.rotation

    def update(self, tcp):
        if tcp.header.frame_id != self.frame:
            return
        stamp = seconds(tcp.header)
        if self.last_tcp is not None and stamp < self.last_tcp:
            self.joints = None
            self.clear()
        self.last_tcp = stamp
        if self.name is None or stamp <= seconds(self.point.header):
            return
        if self.in_tool is None:
            self._publish(tcp.header.stamp, self.center, self.rotation)
        else:
            offset, attitude = self.in_tool
            offset = offset + [0., self._finger_midpoint(stamp), 0.]
            tool = Rotation.from_quat(orientation(tcp.pose))
            self._publish(tcp.header.stamp, position(tcp.pose) + tool.apply(offset), tool * attitude)

    def _publish(self, stamp, xyz, rotation):
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, self.frame
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = map(float, xyz)
        q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
        point = PointStamped(header=pose.header, point=p)
        # A processed image can predate the latest tool sample. Apply its fit on the next tick.
        if self.point is not None and seconds(pose.header) <= seconds(self.point.header):
            return point
        self.point = point
        self.positions[self.name].publish(self.point)
        if self.name in self.poses:
            self.poses[self.name].publish(pose)
        box = BoundingBox3D(center=pose.pose, size=self.sizes[self.name])
        self.boxes.publish(BoundingBox3DArray(header=pose.header, boxes=[box]))
        return point

    def release(self, _event):
        if self.in_tool is not None:
            self.clear()

    def clear(self):
        if self.point is not None:
            self.boxes.publish(BoundingBox3DArray(header=self.point.header))
        self.name = self.in_tool = self.point = None
