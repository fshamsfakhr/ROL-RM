"""Calibrated tabletop search and closed-loop horizontal approach."""

from collections import deque

import numpy as np

from .survey import Survey


def limited(vector, length):
    return vector * min(1., length / max(np.linalg.norm(vector), 1e-9))


class ObjectApproach:
    def __init__(self, plane_z, workspace=None, confidence=.30):
        self.survey = Survey(plane_z, workspace)
        self.ws = self.survey.ws
        self.confidence = confidence
        self.velocity = np.zeros(3)
        self.command = None
        self.stamp = None
        self.forget()

    def forget(self):
        self.mode = "search"
        self.previous = self.xy = None
        self.last_seen = -np.inf
        self.full_hits = 0
        self.partial_fits = deque(maxlen=6)

    def refine_center(self, xy):
        """Refine the hover target with a confirmed object position."""
        if self.full_hits >= 3 and np.linalg.norm(xy - self.xy) <= .035:
            self.xy += .25 * (xy - self.xy)

    def observe(self, stamp, box, xy, confirmed=None):
        if box is None or xy is None or not self.ws.contains(xy):
            return
        switched = self.previous is not None and self.previous.track_id != box.track_id
        if self.full_hits < 3 and (switched or stamp - self.last_seen > 1.2):
            self.forget()
        if self.xy is not None and np.linalg.norm(xy - self.xy) > .035:
            if self.full_hits >= 3:
                return
            self.forget()
        self.previous, self.last_seen = box, stamp
        if confirmed and sum(box.visible_sides) == 3 and box.score >= self.confidence:
            if self.partial_fits and not 0 < stamp - self.partial_fits[-1][0] <= .4:
                self.partial_fits.clear()
            self.partial_fits.append((stamp, xy.copy()))
            if len(self.partial_fits) == self.partial_fits.maxlen:
                points = np.stack([point for _, point in self.partial_fits])
                center = np.median(points, axis=0)
                if np.max(np.linalg.norm(points - center, axis=1)) <= .006:
                    self.xy, self.full_hits = center, 3
        if confirmed is not False and box.fully_visible and box.score >= self.confidence:
            self.full_hits += 1
            weight = 1. / min(self.full_hits, 8)
            self.xy = xy.copy() if self.full_hits == 1 else self.xy + weight * (xy - self.xy)
        elif not self.full_hits:
            self.xy = xy.copy() if self.xy is None else (self.xy + xy) / 2

    def step(self, stamp, actual, marker, box, object_xy, view_offset=None,
             tcp_offset=None, verify_height=None, confirmed=None):
        """Use world coordinates for the finger marker and the measured object position."""
        last, self.stamp = self.stamp, stamp
        dt = min(stamp - last, .08) if last is not None else 0.
        if last is not None and (stamp < last or stamp - last > .5):
            self.forget()
            self.velocity.fill(0.)
            self.command = None
            return actual.copy()
        if self.full_hits < 3:
            self.observe(stamp, box, object_xy, confirmed)
        if self.full_hits >= 3:
            offset = np.zeros(2) if tcp_offset is None else tcp_offset
            goal = np.r_[self.ws.bound(self.xy + offset), self.ws.hover_z_m]
            if self.mode == "hold" or (np.linalg.norm(goal - actual) < .004
                                      and np.linalg.norm(goal - marker) < .003):
                self.mode = "hold"
            else:
                self.mode = "approach"
            return self.advance(actual, marker, goal, .30, dt)
        if self.xy is not None and stamp - self.last_seen < 1.2:
            self.mode = "confirm"
            goal = marker.copy()
            if view_offset is not None:
                goal[:2] = self.ws.bound(self.xy + view_offset)
                goal[2] = self.ws.verify_z_m if verify_height is None else verify_height
            return self.advance(actual, marker, goal, .26, dt)
        self.forget()
        return self.advance(actual, marker, self.survey.goal(actual, stamp), .28, dt)

    def advance(self, actual, marker, goal, speed, dt):
        # Retract in place after losing a target. Only descend near the confirmed XY.
        if np.linalg.norm(goal[:2] - actual[:2]) > .012 or np.linalg.norm(self.velocity[:2]) > .04:
            goal = goal.copy()
            goal[2] = max(self.ws.transit_z_m, goal[2])
            if actual[2] < self.ws.transit_z_m - .005:
                goal[:2] = actual[:2]
        # Integrate the last command; the ROS echo can be a camera frame behind.
        if self.command is None or np.linalg.norm(marker - self.command) > .06:
            self.command = marker.copy()
            self.velocity.fill(0.)
        delta = goal - self.command
        # Brake as the remaining distance shrinks. Ramp changes in speed and direction.
        braking_speed = np.sqrt(2 * .20 * np.linalg.norm(delta))
        desired = limited(5.5 * delta, min(speed, braking_speed))
        change = limited(desired - self.velocity, .60 * dt)
        command = self.command + (self.velocity + .5 * change) * dt
        self.velocity += change
        command = actual + limited(command - actual, .045)
        command[2] = max(command[2], min(marker[2], self.ws.hover_z_m))
        self.command = command
        return command
