"""Bridge manual target edits and ROS commands to Cartesian impedance."""

import time

import numpy as np

from ..constants import NS, PREFIX
from .target import TargetMarker, configure_motion
from .wrist import Wrist


class TargetFollower:
    def __init__(self, stage, controller, *, max_speed, max_acceleration):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Empty
        from std_srvs.srv import Trigger

        self.controller, self.PoseStamped, self.Trigger = controller, PoseStamped, Trigger
        configure_motion(controller, max_speed, max_acceleration)
        links = controller.view.get_link_transforms()[0].astype(float)
        pose = links[controller.tcp]
        self.wrist = Wrist(pose)
        self.marker = TargetMarker(stage, pose[:3] + self.wrist.offset)
        self.last_target = self.marker.read()
        self.manual_until = self.retry_at = self.last_publish = 0.
        self.manual_stamp_ns, self.ready = -1, False
        self.future = self.executor = self.node = None
        self.context = Context()
        try:
            self.marker.frame_robot(links[controller.base, :3])
            rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
            self.node = rclpy.create_node("target_following", context=self.context)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.command = self.node.create_publisher(PoseStamped, PREFIX + "/target_pose", 1)
            self.target_publisher = self.node.create_publisher(PoseStamped, "/target_following/target_pose", 1)
            self.manual_override = self.node.create_publisher(Empty, "/target_following/manual_override", 1)
            self.override_event = Empty()
            self.node.create_subscription(PoseStamped, "/target_following/set_target", self._set_target, 1)
            self.selector = self.node.create_client(Trigger, NS + "/select_controller/cartesian")
        except BaseException:
            self.close()
            raise

    def _set_target(self, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if time.monotonic() < self.manual_until or (stamp_ns and stamp_ns <= self.manual_stamp_ns):
            return
        p, q = message.pose.position, message.pose.orientation
        if (message.header.frame_id == "world" and np.isfinite([p.x, p.y, p.z]).all()
                and self.wrist.heading([q.x, q.y, q.z, q.w])):
            self.last_target = self.marker.write((p.x, p.y, p.z))
        else:
            self.node.get_logger().warning("set_target needs finite world coordinates and a downward orientation")

    def _select_cartesian(self):
        if self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            self.ready = result.success
            self.retry_at = time.monotonic() + 1.
            if self.ready:
                print("TARGET FOLLOWING READY: select /World/target and drag with W (Move).", flush=True)
            else:
                self.node.get_logger().warning("Cartesian selection: " + result.message)
        self.ready = self.ready and self.controller.enabled and self.controller.owner_active
        if (not self.ready and self.future is None and time.monotonic() >= self.retry_at
                and self.selector.service_is_ready()):
            self.future = self.selector.call_async(self.Trigger.Request())
        return self.ready

    def update(self):
        if self.controller.closed:
            return
        stamp = self.controller._simulation_time()
        stamp_ns = round(stamp * 1e9)
        if stamp < self.last_publish or stamp_ns < self.manual_stamp_ns:
            self.last_publish = self.manual_until = 0.
            self.manual_stamp_ns = -1
        # Observe drags before draining ROS so queued commands cannot undo an edit.
        target = self.marker.read()
        if target != self.last_target:
            self.last_target = target
            self.manual_stamp_ns = stamp_ns
            self.manual_until = time.monotonic() + .5
            self.wrist.heading(self.controller.arm.pose()[3:])
            self.manual_override.publish(self.override_event)
        for _ in range(2):
            self.executor.spin_once(timeout_sec=0)
        if not self._select_cartesian() or stamp - self.last_publish < .005:
            return
        self.last_publish = stamp
        target = np.array(self.last_target)
        if not np.isfinite(target).all():
            return
        message = self.PoseStamped()
        message.header.frame_id = "world"
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        self.wrist.command(message.pose, self.controller.arm.pose(), target)
        self.command.publish(message)
        p, q = message.pose.position, message.pose.orientation
        p.x, p.y, p.z = map(float, target)
        q.x, q.y, q.z, q.w = map(float, self.wrist.orientation)
        self.target_publisher.publish(message)

    def close(self):
        if self.future is not None:
            self.future.cancel()
        if self.node is not None:
            if self.executor is not None:
                self.executor.shutdown()
            self.node.destroy_node()
        self.context.try_shutdown()
        self.marker.close()
