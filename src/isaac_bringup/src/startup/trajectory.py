"""Synchronise and monitor joint trajectory actions for a measured start pose."""

from dataclasses import dataclass
import math

from ..constants import ARM_CONTROLLERS, NS


@dataclass
class JointGroup:
    joints: list
    target: list
    tolerance: float
    stop_tolerance: float
    velocity: float
    acceleration: float
    jerk: float

    def delta(self, start):
        return max(abs(a - b) for a, b in zip(start, self.target))

    def duration(self, start, seconds):
        # Peak derivatives of the zero-velocity, zero-acceleration quintic.
        delta = self.delta(start)
        return max(seconds, 1.875 * delta / self.velocity,
                   math.sqrt(5.774 * delta / self.acceleration),
                   (60 * delta / self.jerk) ** (1 / 3))


class Trajectory:
    def __init__(self, monitor, name, controller):
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient

        self.name, self.wait = name, monitor.wait_for
        self.client = ActionClient(monitor.node, FollowJointTrajectory,
                                   f"{NS}/{controller}/follow_joint_trajectory")
        self.sent = self.handle = self.result = None

    def send(self, group, start, duration):
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = group.joints
        zeros = [0.] * len(start)
        for positions, seconds in ((start, 0.), (group.target, duration)):
            point = JointTrajectoryPoint(positions=positions, velocities=zeros, accelerations=zeros)
            t = point.time_from_start
            t.sec, t.nanosec = divmod(round(seconds * 1e9), 1_000_000_000)
            goal.trajectory.points.append(point)
        self.sent = self.client.send_goal_async(goal)

    def accept(self):
        self.wait(self.sent.done, 10)
        self.handle = self.sent.result()
        if not self.handle.accepted:
            raise RuntimeError(f"Controller rejected {self.name} target")
        self.result = self.handle.get_result_async()

    def completed(self):
        from action_msgs.msg import GoalStatus
        if not self.result.done():
            return False
        reply = self.result.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
            raise RuntimeError(f"{self.name} trajectory failed: {reply.result.error_string} "
                               f"(status={reply.status}, code={reply.result.error_code})")
        return True

    def cancel(self):
        if self.sent is None:
            return
        if self.handle is None:
            self.wait(self.sent.done, 3)
            self.handle = self.sent.result()
        if self.handle.accepted and (self.result is None or not self.result.done()):
            cancel = self.handle.cancel_goal_async()
            self.wait(cancel.done, 3)
            if not cancel.result().goals_canceling:
                raise RuntimeError("Controller did not accept cancellation")
            print(f"{self.name} cancellation accepted. Controller will decelerate and hold.", flush=True)


def run_trajectories(monitor, groups, start, mode, seconds):
    durations = {name: group.duration(start[name], seconds) for name, group in groups.items()}
    duration = max(durations.values())
    if mode == "effort":
        durations = dict.fromkeys(groups, duration)
    actions = {}
    try:
        # Check every server before moving either part of the robot.
        for name in groups:
            controller = ARM_CONTROLLERS[mode] if name == "arm" else "gripper_controller"
            actions[name] = Trajectory(monitor, name, controller)
            monitor.wait_for(actions[name].client.server_is_ready, 10)
        for name, action in actions.items():
            action.send(groups[name], start[name], durations[name])
        for action in actions.values():
            action.accept()
        timings = ", ".join(f"{name} {value:.2f} s" for name, value in durations.items())
        print(f"Moving with {mode} control: {timings} (simulation time)...", flush=True)
        # Evaluate all actions, even when the first is pending, to catch early failures.
        monitor.wait_for(lambda: all([a.completed() for a in actions.values()]), max(180, duration * 10))
    except (KeyboardInterrupt, Exception):
        monitor.cancelling = True
        for action in actions.values():
            try:
                action.cancel()
            except Exception as error:
                print(f"Could not confirm {action.name} cancellation: {error}", flush=True)
        raise
    finally:
        for action in actions.values():
            action.client.destroy()
