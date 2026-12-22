"""World-frame XYZW rotations and speed-limited equilibria."""
import math

import numpy as np


def normalize_quaternion(quaternion):
    q = np.asarray(quaternion, dtype=float)
    length = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(length) or length < 1e-12:
        raise ValueError("Quaternion must contain four finite values with nonzero norm")
    return q / length


def rotate(q, vector):
    return vector + 2 * np.cross(q[:3], q[3] * vector + np.cross(q[:3], vector))


def rotation(q):
    q = np.asarray(q, dtype=float)
    return np.column_stack([rotate(q, axis) for axis in np.eye(3)])


def multiply(a, b):
    return np.r_[a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]),
                 a[3] * b[3] - np.dot(a[:3], b[:3])]


def _relative(target, current):
    q = multiply(target, np.r_[-current[:3], current[3]])
    # q and -q describe the same rotation. Resolve the 180-degree tie consistently.
    sign = q[3] if abs(q[3]) > 1e-14 else q[np.argmax(np.abs(q[:3]))]
    return -q if sign < 0 else q


def orientation_error(target_quaternion, current_quaternion):
    """World-frame quaternion vector with magnitude sin(angle / 2)."""
    return _relative(normalize_quaternion(target_quaternion),
                     normalize_quaternion(current_quaternion))[:3]


class PoseReference:
    """Filter pose commands and bound equilibrium motion in simulation seconds."""

    def __init__(self, position, quaternion, filter_rate=20.0,
                 max_linear_speed=0.1, max_angular_speed=0.5, max_linear_acceleration=0.0):
        self.position = np.asarray(position, dtype=float).copy()
        self.quaternion = normalize_quaternion(quaternion)
        self.filter_rate = float(filter_rate)
        self.max_linear_speed = float(max_linear_speed)
        self.max_angular_speed = float(max_angular_speed)
        self.max_linear_acceleration = float(max_linear_acceleration)
        self.linear_velocity = np.zeros(3)
        self._target_velocity = np.zeros(3)
        self._previous_target = self.position.copy()
        if (self.position.shape != (3,) or not np.all(np.isfinite(self.position))
                or not all(math.isfinite(v) and v > 0 for v in
                           (self.filter_rate, self.max_linear_speed, self.max_angular_speed))):
            raise ValueError("Pose and filter settings must be finite; rates must be positive")
        if not math.isfinite(self.max_linear_acceleration) or self.max_linear_acceleration < 0:
            raise ValueError("max_linear_acceleration must be finite and nonnegative")

    def update(self, target_position, target_quaternion, dt):
        dt = float(dt)
        target = np.asarray(target_position, dtype=float)
        target_q = normalize_quaternion(target_quaternion)
        if target.shape != (3,) or not np.all(np.isfinite(target)):
            raise ValueError("Target position must contain three finite values")
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and nonnegative")
        if dt == 0:
            return self.position.copy(), self.quaternion.copy()
        alpha = -math.expm1(-self.filter_rate * dt)
        delta = target - self.position
        distance = np.linalg.norm(delta)
        linear_step = self.max_linear_speed * dt
        if self.max_linear_acceleration:
            # Filter before clipping: viewport poses arrive in discrete frames,
            # so clipping their raw derivative would underestimate slow motion.
            self._target_velocity += -math.expm1(-dt/.04) * (
                (target-self._previous_target)/dt-self._target_velocity)
            speed = np.linalg.norm(self._target_velocity)
            self._target_velocity *= min(1., self.max_linear_speed/max(speed, 1e-12))
            # Brake relative to the moving target; a stationary-target stopping
            # distance alone creates unnecessary lag during a continuous drag.
            correction = min(self.filter_rate*distance,
                             math.sqrt(2*.8*self.max_linear_acceleration*distance))
            desired_velocity = self._target_velocity+delta*(correction/max(distance, 1e-12))
            speed = np.linalg.norm(desired_velocity)
            desired_velocity *= min(1., self.max_linear_speed/max(speed, 1e-12))
            change = desired_velocity-self.linear_velocity
            change *= min(1., self.max_linear_acceleration*dt/max(np.linalg.norm(change), 1e-12))
            self.position += (self.linear_velocity+.5*change)*dt
            self.linear_velocity += change
        else:
            previous_position = self.position.copy()
            if distance <= min(1e-10, linear_step):
                self.position = target.copy()
            elif distance:
                self.position += delta * min(alpha, linear_step / distance)
            # Keep a live state if acceleration limiting is enabled later.
            self.linear_velocity = (self.position-previous_position)/dt
            self._target_velocity.fill(0.)
        self._previous_target = target.copy()

        rotation = _relative(target_q, self.quaternion)
        vector_norm = np.linalg.norm(rotation[:3])
        angle = 2 * math.atan2(vector_norm, max(0.0, rotation[3]))
        angular_step = self.max_angular_speed * dt
        if angle <= min(1e-10, angular_step):
            self.quaternion = target_q if np.dot(target_q, self.quaternion) >= 0 else -target_q
        elif vector_norm:
            half_step = 0.5 * min(alpha * angle, angular_step)
            increment = np.r_[rotation[:3] * (math.sin(half_step) / vector_norm),
                              math.cos(half_step)]
            self.quaternion = normalize_quaternion(multiply(increment, self.quaternion))
        return self.position.copy(), self.quaternion.copy()
