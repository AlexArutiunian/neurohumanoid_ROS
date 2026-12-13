"""Bounded angular visual servoing; pure math, no ROS or hardware dependencies."""

import math

import numpy as np

from .wrist_orientation import JOINTS, unit_vector, wrist_rotation


def camera_basis(mount):
    forward = unit_vector(mount['optical_axis_in_gripper'])
    up = np.asarray(mount['sensor_up_in_gripper'], dtype=float)
    up = unit_vector(up - forward * np.dot(up, forward))
    right = unit_vector(np.cross(forward, up))
    return np.column_stack((right, -up, forward))


def angular_velocity(
    raw,
    origins,
    mount,
    normalized_ray,
    joints,
    gain=0.5,
    damping=0.08,
    bounds=None,
    desired_ray=None,
    max_speed=None,
    return_blocked=False,
    commanded=None,
    blocked_directions=None,
):
    """Image-bearing Jacobian in radian joint units; no translational chase."""
    zero = mount.get('encoder_zero', 2048)
    resolution = mount.get('encoder_resolution', 4096)
    basis = camera_basis(mount)
    current = wrist_rotation(raw, origins, zero, resolution) @ basis
    ray = np.array([normalized_ray[0], normalized_ray[1], 1.0])
    world_ray = current @ ray
    jacobian = np.zeros((2, len(joints)))
    eps = 0.01
    for col, name in enumerate(joints):
        shifted = dict(raw)
        shifted[name] += eps * resolution / (2 * math.pi)
        candidate = wrist_rotation(shifted, origins, zero, resolution) @ basis
        projected = candidate.T @ world_ray
        if projected[2] <= 0.1:
            empty = np.zeros(len(joints))
            return (empty, list(joints)) if return_blocked else empty
        jacobian[:, col] = (projected[:2] / projected[2] - ray[:2]) / eps
    error = np.asarray(normalized_ray, dtype=float) - (
        np.zeros(2) if desired_ray is None else np.asarray(desired_ray, dtype=float)
    )
    # Redistribute correction if an actuator cannot move outwards at a limit.
    # This matters for redundant elbow+wrist pitch, rather than clipping half
    # the solution and leaving the other half needlessly underused.
    active = list(range(len(joints)))
    velocity = np.zeros(len(joints))
    blocked_names = []
    while active:
        j = jacobian[:, active]
        weights = []
        for idx in active:
            if bounds is None:
                weights.append(1.0)
            else:
                lower, upper = bounds[joints[idx]]
                distance = min(raw[joints[idx]] - lower, upper - raw[joints[idx]])
                weights.append(1.0 + 2.0 * max(0.0, 1.0 - distance / 80.0))
        solution = -gain * np.linalg.solve(j.T @ j + damping**2 * np.diag(weights), j.T @ error)
        blocked = []
        for idx, value in zip(active, solution, strict=True):
            if bounds is not None:
                lower, upper = bounds[joints[idx]]
                # Saturation belongs to the commanded trajectory as well as
                # the encoder. A servo can settle a few ticks short of its
                # target; that does not make more outward commands available.
                position = raw[joints[idx]]
                goal = position if commanded is None else commanded[joints[idx]]
                at_lower = position <= lower + 2 or goal <= lower + 2
                at_upper = position >= upper - 2 or goal >= upper - 2
                unavailable = (blocked_directions or {}).get(joints[idx], 0)
                if (
                    (at_lower and value < 0)
                    or (at_upper and value > 0)
                    or unavailable == 2
                    or value * unavailable > 0
                ):
                    blocked.append(idx)
                    blocked_names.append(joints[idx])
        if not blocked:
            velocity[active] = solution
            break
        active = [idx for idx in active if idx not in blocked]
    if max_speed is not None and np.max(np.abs(velocity)) > max_speed:
        velocity *= max_speed / np.max(np.abs(velocity))
    return (velocity, blocked_names) if return_blocked else velocity


class BoundedMotion:
    def __init__(
        self,
        joints,
        bounds,
        speed,
        acceleration,
        max_excursion_ticks,
        resolution=4096,
        max_following_error_ticks=None,
    ):
        if not joints or len(set(joints)) != len(joints) or any(j not in JOINTS for j in joints):
            raise ValueError('Specify unique arm joints; gripper tracking is forbidden')
        if min(speed, acceleration, resolution) <= 0 or (
            max_excursion_ticks is not None and max_excursion_ticks <= 0
        ):
            raise ValueError('Motion limits must be positive')
        self.joints, self.bounds = list(joints), bounds
        self.speed, self.acceleration = speed, acceleration
        self.excursion, self.resolution = max_excursion_ticks, resolution
        self.anchor = None
        self.goal = None
        self.velocity = np.zeros(len(joints))
        self.limited = []
        self.following = (
            max(4.0, speed * resolution / (2 * math.pi) * 0.3)
            if max_following_error_ticks is None
            else max_following_error_ticks
        )

    def effective_bounds(self, name):
        lower, upper = self.bounds[name]
        if self.excursion is not None:
            lower = max(lower, self.anchor[name] - self.excursion)
            upper = min(upper, self.anchor[name] + self.excursion)
        return lower, upper

    def reset(self, positions):
        for name, (lower, upper) in self.bounds.items():
            if not lower <= positions[name] <= upper:
                raise ValueError(f'{name} outside safe bounds: {positions[name]} not in [{lower},{upper}]')
        self.anchor = dict(positions)
        self.goal = dict(positions)
        self.velocity[:] = 0

    def stop(self, positions):
        self.goal = {
            name: (value if name in self.joints or self.anchor is None else self.anchor[name])
            for name, value in positions.items()
        }
        self.velocity[:] = 0
        self.limited = []

    def step(self, wanted, measured, dt):
        if self.anchor is None:
            raise RuntimeError('Motion controller has not been anchored')
        if not 0 < dt <= 0.15 or not np.isfinite(wanted).all():
            self.stop(measured)
            return dict(self.goal)
        wanted = np.clip(wanted, -self.speed, self.speed)
        self.velocity += np.clip(wanted - self.velocity, -self.acceleration * dt, self.acceleration * dt)
        ticks_per_rad = self.resolution / (2 * math.pi)
        result = dict(self.goal)
        self.limited = []
        for i, name in enumerate(self.joints):
            lower, upper = self.effective_bounds(name)
            # Never build a distant queue while a motor is blocked.
            start = float(
                np.clip(self.goal[name], measured[name] - self.following, measured[name] + self.following)
            )
            requested = start + self.velocity[i] * dt * ticks_per_rad
            result[name] = float(
                np.clip(
                    np.clip(requested, lower, upper),
                    measured[name] - self.following,
                    measured[name] + self.following,
                )
            )
            if requested < lower or requested > upper:
                self.limited.append(name)
            if result[name] in (lower, upper):
                self.velocity[i] = 0
        self.goal = result
        return dict(result)
