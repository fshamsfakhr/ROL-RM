"""Run a Cartesian torque servo on a fixed-base FR3 articulation."""
import math

import numpy as np

from ..constants import JOINTS
from .impedance import make_law
from .reference import PoseReference, multiply, normalize_quaternion, rotate


class Arm:
    def __init__(self, view, settings):
        if view.count != 1 or not view.shared_metatype.fixed_base:
            raise ValueError("Cartesian impedance requires one fixed-base FR3")
        self.view = view
        meta = view.shared_metatype
        self.joints = np.array([meta.dof_names.index(name) for name in JOINTS])
        self.tcp = meta.link_names.index("fr3_hand_tcp")
        self.base = meta.link_names.index("fr3_link0")
        # PhysX's Jacobian is evaluated at the centre of mass of each link.
        if np.linalg.norm(view.get_coms()[0, self.tcp, :3]) > 1e-7:
            raise ValueError("fr3_hand_tcp must have its COM at the TCP origin")
        self.effort_limits = view.get_dof_max_forces()[0, self.joints].astype(float)
        if not np.all(np.isfinite(self.effort_limits)) or np.any(self.effort_limits <= 0):
            raise ValueError("FR3 effort limits must be finite and positive")
        self.forces = np.zeros((1, view.max_dofs), dtype=np.float32)
        self.indices = np.array([0], dtype=np.uint32)
        limits = view.get_dof_limits()[0, self.joints].astype(float)
        self.model = {"lower": limits[:, 0].tolist(), "upper": limits[:, 1].tolist(),
                      "velocity": view.get_dof_max_velocities()[0, self.joints].astype(float).tolist()}
        self.disable()
        self.configure(settings)

    def configure(self, settings):
        self.law = make_law(settings)
        self.settings = settings
        self.filter = {k: settings[k] for k in ("filter_rate", "max_linear_speed",
                                                "max_angular_speed", "max_linear_acceleration")}
        if self.enabled:
            for key, value in self.filter.items():
                setattr(self.reference, key, value)

    def pose(self):
        return self.view.get_link_transforms()[0, self.tcp].astype(float)

    def _bias(self):
        return (self.view.get_gravity_compensation_forces()[0, self.joints].astype(float)
                + self.view.get_coriolis_and_centrifugal_compensation_forces()[0, self.joints])

    @property
    def enabled(self):
        return self.reference is not None

    def disable(self):
        self.reference = self.target = None

    def set_enabled(self, enabled):
        if not enabled:
            self.disable()
            return
        if self.enabled:
            return
        pose = self.pose()
        self.q_null = self.view.get_dof_positions()[0, self.joints].astype(float)
        # Start at gravity hold to avoid a torque ramp from zero.
        self.previous_torque = np.clip(self._bias(), -self.effort_limits, self.effort_limits)
        self.reference = PoseReference(pose[:3], pose[3:], **self.filter)
        self.target = pose[:3].copy(), self.reference.quaternion.copy()

    def set_target(self, message):
        if not self.enabled:
            raise ValueError("Select Cartesian mode before sending a target pose")
        p, q = message.pose.position, message.pose.orientation
        position = np.array([p.x, p.y, p.z])
        quaternion = normalize_quaternion([q.x, q.y, q.z, q.w])
        if not np.all(np.isfinite(position)):
            raise ValueError("Target position must be finite")
        if message.header.frame_id == "fr3_link0":
            base = self.view.get_link_transforms()[0, self.base].astype(float)
            bq = normalize_quaternion(base[3:])
            position = base[:3] + rotate(bq, position)
            quaternion = normalize_quaternion(multiply(bq, quaternion))
        elif message.header.frame_id != "world":
            raise ValueError("Target frame_id must be world or fr3_link0")
        current = self.pose()
        angle = 2 * math.acos(min(1., abs(np.dot(quaternion, normalize_quaternion(current[3:])))))
        if np.linalg.norm(position - current[:3]) > .15 or angle > math.pi / 3:
            raise ValueError("Target must be within 0.15 m and 60 degrees of the current TCP")
        self.target = position, quaternion

    def step(self, dt, pose, payload):
        joints = self.joints
        # Position drives take priority even before a ROS mode notification.
        if np.any(self.view.get_dof_stiffnesses()[0, joints] > 0):
            self.disable()
            return
        q = self.view.get_dof_positions()[0, joints].astype(float)
        dq = self.view.get_dof_velocities()[0, joints].astype(float)
        jacobian = self.view.get_jacobians()[0, self.tcp - 1][:, joints].astype(float)
        mass = self.view.get_generalized_mass_matrices()[0][np.ix_(joints, joints)].astype(float)
        previous = self.reference.position.copy()
        position, quaternion = self.reference.update(*self.target, dt)
        velocity = None
        if self.settings["velocity_feedforward"] and dt > 0:
            velocity = np.r_[(position - previous) / dt, np.zeros(3)] * self.settings["velocity_feedforward"]
        bias = self._bias()
        if payload.mass:
            bias += payload.torque(pose, jacobian)
        torque = self.law.torque(q, dq, pose[:3], pose[3:], jacobian,
                                 position, quaternion, self.q_null, bias, mass, dt, velocity)
        if not np.all(np.isfinite(torque)):
            raise ValueError("Non-finite Cartesian torque")
        # Franka-style 1000 Nm/s slew limit, scaled by actual physics dt.
        torque = np.clip(torque, -self.effort_limits, self.effort_limits)
        self.previous_torque += np.clip(torque - self.previous_torque, -1000 * dt, 1000 * dt)
        self.forces[0, joints] = self.previous_torque
        self.view.set_dof_actuation_forces(self.forces, self.indices)
