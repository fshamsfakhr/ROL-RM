"""Impedance law with modal damping and joint-space nullspace control."""
import math

import numpy as np

from .reference import orientation_error


class CartesianImpedance:
    """Cartesian spring/damper plus a damped projected joint-posture spring."""

    def __init__(self, stiffness=(600., 600., 600., 60., 60., 60.),
                 damping_ratio=1.0, nullspace_stiffness=5.0, regularization=1e-6):
        self.stiffness = np.asarray(stiffness, dtype=float)
        damping_ratio = np.broadcast_to(np.asarray(damping_ratio, dtype=float), (6,))
        self.nullspace_stiffness = float(nullspace_stiffness)
        self.regularization = float(regularization)
        if (self.stiffness.shape != (6,) or not np.all(np.isfinite(self.stiffness))
                or np.any(self.stiffness <= 0) or not np.all(np.isfinite(damping_ratio))
                or np.any(damping_ratio < 0) or not math.isfinite(self.nullspace_stiffness)
                or self.nullspace_stiffness < 0 or not math.isfinite(self.regularization)
                or self.regularization <= 0):
            raise ValueError("Invalid Cartesian stiffness, damping, or nullspace settings")
        self.damping = 2 * np.sqrt(self.stiffness) * damping_ratio
        # A coupled mechanical mode has one damping ratio. For axis-specific
        # ratios, conservatively use their maximum in the mass-aware law.
        self.damping_ratio = float(np.max(damping_ratio))
        self.nullspace_damping = 2 * math.sqrt(self.nullspace_stiffness)
        # Quaternion-vector error is half the rotation angle near equilibrium.
        self._effective_stiffness = self.stiffness * [1., 1., 1., .5, .5, .5]
        self._ridge = np.eye(6) * self.regularization

    def torque(self, q, dq, position, quaternion, jacobian,
               target_position, target_quaternion, q_null, bias=None, mass=None, dt=None,
               target_velocity=None):
        """Return joint efforts with physical modal damping when mass is given.

        Without mass, use Franka's example damping. With mass, account for the
        actual joint inertia and spring modes; ratio 1 gives critical damping.
        Optional dt integrates damping implicitly for light simulated wrists.
        Optional world-frame target twist damps relative to a moving reference.
        """
        q, dq = np.asarray(q), np.asarray(dq)
        jacobian = np.asarray(jacobian)
        if target_velocity is not None:
            target_velocity = np.asarray(target_velocity, dtype=float)
            if target_velocity.shape != (6,) or not np.isfinite(target_velocity).all():
                raise ValueError("Target velocity must contain six finite values")
        error = np.r_[np.asarray(target_position) - position,
                      orientation_error(target_quaternion, quaternion)]
        torque = jacobian.T @ (self.stiffness * error)
        if self.nullspace_stiffness:
            projector = np.eye(7) - jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + self._ridge, jacobian)
            torque += self.nullspace_stiffness * (projector @ (np.asarray(q_null) - q))
        if mass is None:
            velocity = jacobian @ dq
            if target_velocity is not None:
                velocity -= target_velocity
            torque -= jacobian.T @ (self.damping * velocity)
            if self.nullspace_stiffness:
                torque -= self.nullspace_damping * (projector @ dq)
        else:
            mass = np.asarray(mass)
            stiffness = (jacobian.T * self._effective_stiffness) @ jacobian
            if self.nullspace_stiffness:
                stiffness += self.nullspace_stiffness * projector
            # Whiten by inertia, damp each spring mode, then transform back.
            # No Cartesian-inertia inverse is needed at a singular Jacobian.
            root = np.linalg.cholesky(mass)
            modes = np.linalg.solve(root, stiffness)
            modes = np.linalg.solve(root, modes.T).T
            values, vectors = np.linalg.eigh((modes + modes.T) * .5)
            vectors = root @ vectors
            damping = (vectors * (2 * self.damping_ratio
                       * np.sqrt(np.maximum(values, 0.)))) @ vectors.T
            velocity = dq
            if target_velocity is not None:
                # Match the moving equilibrium without adding nullspace motion.
                desired_dq = jacobian.T @ np.linalg.solve(
                    jacobian @ jacobian.T + self._ridge, target_velocity)
                velocity = dq-desired_dq
            torque -= damping @ velocity
            if dt is not None:
                # tau = spring - D*dq_next, dq_next = dq + dt*inv(M)*tau.
                torque = mass @ np.linalg.solve(mass + dt * damping, torque)
        if bias is not None:
            torque += bias
        return torque


def make_law(settings):
    for name in ("filter_rate", "max_linear_speed", "max_angular_speed", "damping_ratio"):
        value = settings[name]
        if not math.isfinite(value) or value <= 0:
            raise ValueError(name + " must be finite and positive")
    feedforward = settings.get("velocity_feedforward", 0.)
    if not math.isfinite(feedforward) or not 0 <= feedforward <= 1:
        raise ValueError("velocity_feedforward must be between zero and one")
    acceleration = settings.get("max_linear_acceleration", 0.)
    if not math.isfinite(acceleration) or acceleration < 0:
        raise ValueError("max_linear_acceleration must be finite and nonnegative")
    return CartesianImpedance(settings["stiffness"], settings["damping_ratio"],
                              settings["nullspace_stiffness"])


def parameter_callback(arm):
    """Validate all proposed changes together before updating the live servo."""
    def update(parameters):
        from rcl_interfaces.msg import SetParametersResult
        settings = arm.settings.copy()
        settings.update({p.name: p.value for p in parameters if p.name in settings})
        try:
            arm.configure(settings)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)
    return update
