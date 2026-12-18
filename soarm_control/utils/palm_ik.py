"""SO101 kinematics. XYZ in metres, encoder readings in ticks, no I/O."""

import math

import numpy as np

from .visual_servo import camera_basis
from .wrist_orientation import JOINTS, rotation

TICKS = 4096 / math.tau
ARM = JOINTS[:4]
MIN_GAP = 0.12


def forward(driver, positions):
    """Pose of gripper_link and world-space joint axes, using the loaded URDF."""
    zero = driver.mount.get('encoder_zero', 2048)
    rot, pos = np.eye(3), np.zeros(3)
    axes = {}
    for name in JOINTS:
        pos = pos + rot @ driver.link_offsets[name]
        r, p, y = driver.origins[name]
        origin = zero[name] if isinstance(zero, dict) else zero
        rot = rot @ rotation(2, y) @ rotation(1, p) @ rotation(0, r)
        rot = rot @ rotation(2, (positions[name] - origin) / TICKS)
        axes[name] = (pos, rot[:, 2])
    return rot, pos, axes


def tool_pose(driver, positions):
    rot, pos, axes = forward(driver, positions)
    tip = pos + rot @ driver.link_offsets['gripper_frame_joint']
    return tip, rot @ camera_basis(driver.mount), axes


def bounded_step(jac, desired, lo, hi, damping):
    """Damped least squares, redistributing motion from saturated joints."""
    delta = np.clip(np.zeros(len(lo)), lo, hi)
    free = np.flatnonzero(lo < hi)
    while free.size:
        j = jac[:, free]
        residual = desired - jac @ delta
        wanted = j.T @ np.linalg.solve(j @ j.T + damping**2 * np.eye(3), residual)
        bounded = np.clip(wanted, lo[free], hi[free])
        if np.array_equal(wanted, bounded):
            delta[free] = bounded
            break
        k = np.argmax(abs(wanted - bounded))
        delta[free[k]] = bounded[k]
        free = np.delete(free, k)
    return delta


class PalmIK:
    """Fixed world target. Never chase a person's moving hand."""

    def __init__(self, driver, profile):
        self.basis = camera_basis(profile)
        self.tip_camera = np.asarray(profile['tip_in_camera_m'], dtype=float)
        if self.tip_camera.shape != (3,) or not 0.005 < np.linalg.norm(self.tip_camera) < 0.3:
            raise ValueError('Measure tip_in_camera_m in the unflipped RGB optical frame')
        self.bounds = {}
        for name in ARM:
            lo, hi = driver.motion.effective_bounds(name)
            a, b = driver.urdf_bounds[name]
            self.bounds[name] = (max(lo, a) + 4, min(hi, b) - 4)
        self.driver = driver

    def pose(self, positions):
        rot, origin, axes = forward(self.driver, positions)
        tip = origin + rot @ self.driver.link_offsets['gripper_frame_joint']
        return tip, rot @ self.basis, axes

    def world(self, positions, xyz):
        tip, basis, _ = self.pose(positions)
        return tip + basis @ (xyz - self.tip_camera)

    def plan(self, xyz):
        driver = self.driver
        home = driver.positions
        self.start, _, axes = self.pose(home)
        self.target = self.world(home, xyz)
        # Even with all joints unconstrained, the tip cannot leave this sphere.
        links = [*JOINTS[1:], 'gripper_frame_joint']
        radius = sum(np.linalg.norm(driver.link_offsets[n]) for n in links)
        self.min_gap = max(0.0, np.linalg.norm(self.target - axes['shoulder_pan'][0]) - radius)
        direction = self.target - self.start
        self.distance = np.linalg.norm(direction)
        if not np.isfinite(self.distance) or self.distance <= MIN_GAP + 0.01:
            return None
        direction /= self.distance
        limits = []
        for n in ARM:
            lower, upper = self.bounds[n]
            if not lower <= home[n] <= upper:
                return None
            blocked = driver.blocked_directions.get(n, 0)
            lo = 0 if blocked in (-1, 2) else lower - home[n]
            hi = 0 if blocked in (1, 2) else upper - home[n]
            limits.append((lo, hi))
        lo, hi = np.clip(np.array(limits).T / TICKS, -math.radians(12), math.radians(12))
        if not np.any(hi > lo):
            return None

        def at(delta):
            q = {**home, **{n: home[n] + d * TICKS for n, d in zip(ARM, delta, strict=True)}}
            return self.pose(q)

        # Solve in the base frame. Keep the nominal hand inside the depth image
        # along the entire approach, including the return path in reverse.
        length = min(0.10, self.distance - MIN_GAP)
        desired = self.start + direction * length
        delta = np.zeros(4)
        for _ in range(6):
            tip, _, axes = at(delta)
            j = np.column_stack([np.cross(axes[n][1], tip - axes[n][0]) for n in ARM])
            inc = bounded_step(j, desired - tip, lo - delta, hi - delta, 0.025)
            delta += inc
            if np.linalg.norm(inc) < 0.001:
                break
        best = None
        self.progress = 0.0
        for frac in np.linspace(0.05, 1, 20):
            tip, basis, _ = at(delta * frac)
            x, y, z = basis.T @ (self.target - tip) + self.tip_camera
            step = tip - self.start
            along = step @ direction
            if (
                not 0.34 <= z <= 1.1
                or abs(x) > 0.53 * z
                or abs(y) > 0.30 * z
                or along < self.progress
                or np.linalg.norm(step - along * direction) > 0.02
                or np.linalg.norm(step) > length + 1e-6
                or np.linalg.norm(self.target - tip) < MIN_GAP
            ):
                break
            self.progress = along
            if along >= 0.01 and along >= 0.85 * np.linalg.norm(step):
                best = delta * frac * TICKS
                self.remaining = np.linalg.norm(self.target - tip)
        return best
