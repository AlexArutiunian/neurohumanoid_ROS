"""SO101 rotations and a binary image flip with hysteresis; no hardware imports."""

import math

import numpy as np

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']


def rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def unit_vector(value):
    vec = np.asarray(value, dtype=float)
    if vec.shape != (3,) or not np.isfinite(vec).all() or np.linalg.norm(vec) < 1e-8:
        raise ValueError('Expected a finite nonzero 3-vector')
    return vec / np.linalg.norm(vec)


def wrist_rotation(raw, origins, encoder_zero=2048, encoder_resolution=4096):
    if encoder_resolution <= 0:
        raise ValueError('encoder_resolution must be positive')
    result = np.eye(3)
    for name in JOINTS:
        roll, pitch, yaw = origins[name]
        result = result @ rotation(2, yaw) @ rotation(1, pitch) @ rotation(0, roll)
        zero = encoder_zero[name] if isinstance(encoder_zero, dict) else encoder_zero
        result = result @ rotation(2, (raw[name] - zero) * 2 * math.pi / encoder_resolution)
    return result


def vertical_score(world_rotation, optical_axis, sensor_up):
    axis = unit_vector(optical_axis)
    image_up = np.asarray(sensor_up, dtype=float)
    image_up = unit_vector(image_up - axis * np.dot(image_up, axis))
    vertical = float((world_rotation @ axis)[2])
    projection = math.sqrt(max(0.0, 1 - vertical * vertical))
    score = float((world_rotation @ image_up)[2]) / max(projection, 1e-8)
    return score, projection


class BinaryFlip:
    def __init__(self, initial=False, threshold=0.25, dwell=0.4, min_projection=0.25):
        self.flip = bool(initial)
        self.candidate = self.flip
        self.since = None
        self.threshold, self.dwell, self.min_projection = threshold, dwell, min_projection

    def update(self, score, projection, now):
        wanted = self.flip
        if math.isfinite(score) and math.isfinite(projection) and projection > self.min_projection:
            if score > self.threshold:
                wanted = False
            elif score < -self.threshold:
                wanted = True
        if wanted != self.candidate or self.since is None:
            self.candidate, self.since = wanted, now
        if now - self.since >= self.dwell:
            self.flip = self.candidate
        return self.flip
