"""ROS grasp and release services with bilateral contact checks."""
import json
import time

import numpy as np

from ..constants import FINGER_JOINTS, NS
from .contacts import FingerContacts, Payload


class Gripper:
    def __init__(self, controller, group, settings):
        from rclpy.task import Future
        from std_msgs.msg import Empty
        from std_srvs.srv import Trigger
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        self.controller, self.view = controller, controller.view
        meta = self.view.shared_metatype
        self.fingers = np.array([meta.dof_names.index(j) for j in FINGER_JOINTS])
        self.pending = self.held = None
        self.forces = {**settings["grasp_forces"], None: settings["robot"]["finger_max_force"]}
        self.payload = Payload(controller.robot_path, meta.link_names[controller.tcp])
        self.Future, self.Trajectory, self.Point = Future, JointTrajectory, JointTrajectoryPoint
        self.ended = controller.node.create_publisher(Empty, NS + "/grasp_ended", 1)
        self.publisher = controller.node.create_publisher(
            JointTrajectory, NS + "/gripper_controller/joint_trajectory", 1)
        for name in self.forces:
            service = NS + ("/grasp/" + name if name else "/release")
            controller.node.create_service(Trigger, service, self._callback(name), callback_group=group)
        self.contacts = FingerContacts(
            controller.robot_path, settings["grasp_forces"], controller._simulation_time)

    def _positions(self):
        return self.view.get_dof_positions()[0, self.fingers].astype(float)

    def _clear(self):
        if self.held is not None and self.controller.context.ok():
            self.ended.publish(self.ended.msg_type())
        self.held, self.payload.mass = None, 0.
        self.contacts.reset()

    def _held_forces(self):
        if self.held is None:
            return []
        forces = self.contacts.forces(self.held)
        # External finger trajectories bypass /release.
        if not forces or np.max(abs(self._positions() - .04)) < .0005:
            self._clear()
            return []
        return forces

    def _success(self, name, width, forces):
        if name:
            self.payload.capture(name)
        self.held = name
        self.contacts.active = bool(name)
        return True, json.dumps(dict(object=name, width=width, force_n=self.forces[name],
                                     contact_force_n=forces, release_offset_tcp=[0., 0., 0.]))

    def _callback(self, name):
        async def callback(_request, response):
            response.success, response.message = await self._command(name)
            return response
        return callback

    async def _command(self, name):
        if self.pending is not None:
            return False, "Gripper command already in progress"
        if self.controller.closed:
            return False, "Scene is closing"
        forces = self._held_forces() if name else []
        positions = self._positions()
        if forces:
            if name != self.held:
                return False, "Release the held object before grasping another object"
            if min(forces) <= .2 or positions.sum() <= .001:
                return False, "Held-object contact is not currently confirmed; retry grasp"
            return self._success(name, float(positions.sum()), forces)
        self._clear()
        limits = self.view.get_dof_max_forces().copy()
        limits[0, self.fingers] = self.forces[name]
        self.view.set_dof_max_forces(limits, self.controller.arm.indices)
        target = [0., 0.] if name else [.04, .04]
        start = self.Point(positions=positions.tolist(), velocities=[0., 0.])
        end = self.Point(positions=target, velocities=[0., 0.])
        duration = max(.25, 1.875 * max(abs(positions - target)) / .08)
        end.time_from_start.sec, end.time_from_start.nanosec = divmod(round(duration * 1e9), 1_000_000_000)
        self.publisher.publish(self.Trajectory(joint_names=list(FINGER_JOINTS), points=[start, end]))
        if not name and np.max(abs(positions - .04)) < .0005:
            return self._success(None, float(positions.sum()), [])
        self.pending = self.Future()
        self.contacts.reset(active=True)
        self.target, self.start = name, time.monotonic()
        return await self.pending

    def step(self, dt):
        self.contacts.dt = dt
        self._held_forces()
        if self.pending is None:
            return
        positions, name = self._positions(), self.target
        width = float(positions.sum())
        forces = self.contacts.forces(name) if name else []
        contact = min(forces, default=0.) > .2 and width > .001
        reached = contact if name else np.max(abs(positions - .04)) < .0005
        if self.contacts.settled(reached, width):
            self.pending.set_result(self._success(name, width, forces))
            self.pending = None
        elif time.monotonic() - self.start > 25:
            self._clear()
            error = f"Grasp not confirmed for {name}: width={1000*width:.1f} mm, finger contacts={forces} N"
            self.pending.set_result((False, error if name else "Gripper did not open"))
            self.pending = None

    def close(self):
        self.contacts.subscription = None
        if self.pending is not None:
            self.pending.set_result((False, "Simulation stopped before gripper completion"))
        self._clear()
