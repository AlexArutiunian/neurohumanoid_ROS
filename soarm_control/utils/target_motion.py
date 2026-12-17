"""Short world-direction memory for camera-motion compensation and lost-face coast."""

import math

import numpy as np

from .wrist_orientation import unit_vector


class DirectionTarget:
    def __init__(self):
        self.clear()

    def clear(self):
        self.direction = None
        self.velocity = np.zeros(3)
        self.received = self.stamp = 0.0

    def observe(self, world_direction, received, stamp):
        direction = unit_vector(world_direction)
        dt = stamp - self.stamp
        if self.direction is not None and 0.04 <= dt <= 0.5:
            rate = (direction - self.direction) / dt
            rate *= min(1.0, 0.8 / max(np.linalg.norm(rate), 1e-8))
            self.velocity = 0.7 * self.velocity + 0.3 * rate
        else:
            self.velocity[:] = 0
        self.direction, self.received, self.stamp = direction, received, stamp

    def camera_ray(self, camera_rotation, now, timeout, extrapolate=False):
        age = now - self.received
        if self.direction is None or not 0 <= age <= timeout:
            return None
        direction = self.direction + (self.velocity * age if extrapolate else 0)
        ray = camera_rotation.T @ unit_vector(direction)
        return ray[:2] / ray[2] if ray[2] > 0.1 else None


class PanSearch:
    """One bounded sweep in the departure direction; never reverse automatically."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.started = None
        self.phase = 0

    def start(self, now, anchor, direction, bounds, span, timeout):
        self.started, self.timeout = now, timeout
        self.lower, self.upper = max(bounds[0], anchor - span), min(bounds[1], anchor + span)
        self.targets = [self.upper if direction > 0 else self.lower] if direction else []
        self.phase = 0

    def target(self, now, position, blocked_direction=0):
        if self.started is None or now - self.started > self.timeout:
            return None
        while self.phase < len(self.targets):
            target = self.targets[self.phase]
            delta = target - position
            if abs(delta) <= 8 or delta * blocked_direction > 0:
                self.phase += 1
            else:
                return target
        return None


def search_direction(direction, velocity, camera_rotation, positive_pan_rotation):
    """Only a clear observed side may start a sweep."""

    forward, shifted = camera_rotation[:, 2], positive_pan_rotation[:, 2]
    if direction is None or min(np.linalg.norm(forward[:2]), np.linalg.norm(direction[:2])) < 0.1:
        return 0.0, {'reason': 'ambiguous'}

    def wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    yaw = math.atan2(forward[1], forward[0])
    pan_step = wrap(math.atan2(shifted[1], shifted[0]) - yaw)
    if abs(pan_step) < 1e-6:
        return 0.0, {'reason': 'ambiguous'}
    edge = wrap(math.atan2(direction[1], direction[0]) - yaw)
    rate = (direction[0] * velocity[1] - direction[1] * velocity[0]) / np.dot(direction[:2], direction[:2])
    if abs(edge) < math.radians(8):
        return 0.0, {'reason': 'ambiguous'}
    return float(np.sign(edge * pan_step)), dict(
        reason='observed_side',
        edge_deg=math.degrees(edge),
        world_rate_deg_s=math.degrees(rate),
        discard_prediction=bool(edge * rate < 0),
    )


def away_turn(position, bounds):
    """One quarter turn toward the farther operating limit, in motor degrees."""
    lo, hi = bounds
    travel = max((lo - position, hi - position), key=abs)
    return float(np.clip(travel * 360 / 4096, -90, 90))


def sound_turn(forward, shifted, yaw_deg, angle_deg):
    """Signed pan from the camera heading to the caller, in motor degrees."""
    if np.linalg.norm(forward[:2]) < 0.1:
        return None
    yaw = math.atan2(forward[1], forward[0])
    step = math.sin(math.atan2(shifted[1], shifted[0]) - yaw)
    if abs(step) < 1e-6:
        return None
    current = (math.degrees(yaw) - yaw_deg + 180) % 360 - 180
    delta = (angle_deg - current + 180) % 360 - 180
    if abs(delta) > 150:
        return None
    return delta * math.copysign(1, step) if abs(delta) >= 8 else 0.0
