"""ROS feedback shared by homing and direct arm/gripper commands."""

import json
import math
import time

from ..constants import FINGER_JOINTS, GRIPPER_STOP_TOL, GRIPPER_TOL, NS


class JointMonitor:
    def __init__(self, node):
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self.node = node
        self.interrupted = self.cancelling = False
        self.msg = self.description = None
        node.create_subscription(JointState, NS + "/joint_states", self._feedback, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, NS + "/robot_description", self._description, latched)

    def _feedback(self, msg):
        self.msg = msg
        self.received = time.monotonic()

    def _description(self, msg):
        self.description = msg.data

    def interrupt(self, *_):
        # Interrupting a native wait can prevent ROS from receiving cancel replies.
        self.interrupted = True

    def spin_once(self):
        import rclpy
        if self.interrupted and not self.cancelling:
            raise KeyboardInterrupt
        rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.interrupted and not self.cancelling:
            raise KeyboardInterrupt

    def wait_for(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError("No response from FR3. Check that the simulator is playing.")
            self.spin_once()

    def state(self, names):
        msg = self.msg
        if missing := set(names) - set(msg.name):
            raise RuntimeError(f"Missing joint feedback for {sorted(missing)}")
        indices = [msg.name.index(name) for name in names]
        if max(indices) >= min(len(msg.position), len(msg.velocity)):
            raise RuntimeError("Incomplete joint position/velocity feedback")
        pos, vel = [msg.position[i] for i in indices], [msg.velocity[i] for i in indices]
        if not all(math.isfinite(v) for v in pos + vel):
            raise RuntimeError("Non-finite joint feedback")
        return pos, vel

    def print_gripper(self):
        pos, vel = self.state(FINGER_JOINTS)
        if max(map(abs, vel)) >= GRIPPER_STOP_TOL:
            state = "moving"
        elif max(map(abs, pos)) <= GRIPPER_TOL:
            state = "closed"
        elif max(abs(p - 0.04) for p in pos) <= GRIPPER_TOL:
            state = "open"
        else:
            state = "partial"
        print(f"Measured gripper width={sum(pos):.6f} m, state={state}, fingers={[round(p, 7) for p in pos]} m")

    def switch_arm(self, mode):
        from std_srvs.srv import Trigger

        client = self.node.create_client(Trigger, NS + "/select_controller/" + mode)
        try:
            self.wait_for(client.service_is_ready, 10)
            future = client.call_async(Trigger.Request())
            self.wait_for(future.done, 10)
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            return json.loads(response.message)["switched"]
        finally:
            self.node.destroy_client(client)

    def settle(self, groups, check_targets=False, hold=0.25):
        """Require consecutive, fresh simulation timestamps throughout the hold."""
        since = last_stamp = None
        deadline = time.monotonic() + 30
        while True:
            self.spin_once()
            if time.monotonic() - self.received > 2:
                raise TimeoutError("Joint feedback stopped. Check that simulation is playing.")
            metrics, positions, stopped = {}, {}, True
            for name, group in groups.items():
                pos, vel = self.state(group.joints)
                positions[name] = pos
                error = group.delta(pos) if check_targets else 0.
                speed = max(map(abs, vel))
                metrics[name] = (error, speed)
                stopped &= error < group.tolerance and speed < group.stop_tolerance
            if time.monotonic() > deadline:
                raise TimeoutError(f"Requested joints did not settle (error, speed): {metrics}")
            stamp = self.msg.header.stamp.sec + self.msg.header.stamp.nanosec * 1e-9
            if stamp == last_stamp:
                continue
            if last_stamp is not None and not 0 < stamp - last_stamp <= 0.05:
                since = None
            last_stamp = stamp
            if not stopped:
                since = None
                continue
            if since is None:
                since, worst = stamp, metrics.copy()
            for name, values in metrics.items():
                worst[name] = tuple(map(max, worst[name], values))
            if stamp - since >= hold:
                return positions, worst
