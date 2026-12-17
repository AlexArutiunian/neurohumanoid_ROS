"""One short, non-contact greeting, bounded in Cartesian and joint space."""

import math

import numpy as np

from .visual_servo import camera_basis
from .wrist_orientation import JOINTS, rotation

TICKS = 4096 / math.tau
MAX_AGE = 0.32


def reach_goal(driver, xyz):
    """Project a small step along the observed ray onto the allowed SO101 joints."""
    mount, motion = driver.mount, driver.motion
    zero = mount.get('encoder_zero', 2048)
    rot, pos = np.eye(3), np.zeros(3)
    axes = {}
    for name in JOINTS:
        pos = pos + rot @ driver.link_offsets[name]
        r, p, y = driver.origins[name]
        origin = zero[name] if isinstance(zero, dict) else zero
        rot = rot @ rotation(2, y) @ rotation(1, p) @ rotation(0, r)
        rot = rot @ rotation(2, (driver.positions[name] - origin) / TICKS)
        axes[name] = (pos, rot[:, 2])
    tip = pos + rot @ driver.link_offsets['gripper_frame_joint']
    ray = rot @ camera_basis(mount) @ xyz
    direction = ray / np.linalg.norm(ray)
    length = min(0.035, xyz[2] - 0.32)
    jac = np.column_stack([np.cross(axes[n][1], tip - axes[n][0]) for n in driver.joints])
    # Fix the most constrained joint, then solve the remaining displacement again.
    limits = []
    for name in driver.joints:
        lower, upper = motion.effective_bounds(name)
        current = driver.positions[name]
        blocked = driver.blocked_directions.get(name, 0)
        lo = 0 if blocked in (-1, 2) else min(0, lower + 4 - current)
        hi = 0 if blocked in (1, 2) else max(0, upper - 4 - current)
        limits.append((lo, hi))
    lo, hi = np.clip(np.array(limits).T / TICKS, -math.radians(6), math.radians(6))
    delta = np.zeros(len(driver.joints))
    free = np.flatnonzero(lo < hi)
    while free.size:
        j = jac[:, free]
        residual = direction * length - jac @ delta
        wanted = j.T @ np.linalg.solve(j @ j.T + 0.06**2 * np.eye(3), residual)
        bounded = np.clip(wanted, lo[free], hi[free])
        if np.array_equal(wanted, bounded):
            delta[free] = bounded
            break
        k = np.argmax(abs(wanted - bounded))
        delta[free[k]] = bounded[k]
        free = np.delete(free, k)
    step = jac @ delta
    dist = np.linalg.norm(step)
    if dist < 0.008 or step @ direction < 0.65 * dist:
        return None
    return delta * TICKS * min(1.0, length / dist)


class PalmReach:
    def __init__(self, now, stamp):
        self.started, self.after = now, stamp
        self.last = self.good_stamp = self.received = 0.0
        self.phase = 'PalmWait'
        self.result = ''
        self.finished = False
        self.samples = []
        self.flipped = None
        self.missing = False
        self.settling = None
        self.last_status = 'no_frame'

    def observe(self, target, now, stamp):
        if self.result:
            return
        captured = target.header.stamp.sec + target.header.stamp.nanosec / 1e9
        if captured <= self.after or captured <= self.last:
            return
        self.last = captured
        self.last_status = target.status
        point = np.asarray(target.xyz, dtype=float)
        waiting = self.phase == 'PalmWait'
        valid = (
            target.valid
            and target.status == 'ok'
            and 0.8 <= target.confidence <= 1
            and target.header.frame_id == 'wrist_camera_sensor_optical_frame'
            and 0 <= stamp - captured <= MAX_AGE
            and np.isfinite(point).all()
            and (0.36 if waiting else 0.32) <= point[2] <= 1.1
            and abs(point[0]) <= 0.58 * point[2]
            and abs(point[1]) <= 0.34 * point[2]
        )
        # On one missed detection brake immediately. Never coast on the old ray.
        if not waiting and not target.valid and target.status in ('absent', 'no_depth', 'uncertain'):
            if self.flipped == target.flipped and (point[2] == 0 or 0.32 <= point[2] <= 1.1):
                self.missing = True
                return
        if not valid or (
            self.samples
            and (
                self.flipped != target.flipped
                or now - self.received > MAX_AGE
                or captured - self.good_stamp > MAX_AGE
                or np.linalg.norm(point - self.samples[0]) > (0.05 if waiting else 0.14)
            )
        ):
            self.samples.clear()
            if not waiting:
                self.result = 'hand_lost'
            return
        self.missing = False
        self.received, self.good_stamp, self.flipped = now, captured, target.flipped
        if waiting:
            self.samples.append(point)

    def advance(self, driver, now, stamp, dt):
        """Return a bounded joint goal, or None while waiting or after stopping."""
        positions, motion = driver.positions, driver.motion
        if self.result:
            return None
        if now - self.started > 7.5:
            self.result = 'timeout'
            return None
        if self.phase == 'PalmWait':
            if now - self.started > 1.8:
                self.result = 'wave_only'
                return None
            if len(self.samples) < 3:
                return None
            delta = reach_goal(driver, np.median(self.samples, axis=0))
            if delta is None:
                self.result = 'unreachable'
                return None
            self.home = np.array([positions[n] for n in driver.joints], dtype=float)
            self.destination = self.home + delta
            self.phase = 'PalmReach'
            motion.stop(positions)
        if not (0 <= stamp - self.good_stamp <= MAX_AGE and 0 <= now - self.received <= MAX_AGE):
            self.last_status = 'stale_' + self.last_status
            self.result = 'hand_lost'
            return None
        if self.missing:
            self.settling = None
            motion.stop(positions)
            return dict(motion.goal)
        if self.phase == 'PalmPause':
            if now - self.paused < 0.4:
                return None
            self.phase, self.destination = 'PalmReturn', self.home
        current = np.array([positions[n] for n in driver.joints])
        command = np.array([motion.goal[n] for n in driver.joints])
        if np.max(np.abs(current - command)) > min(motion.following, 22):
            self.result = 'following_error'
            return None
        error = np.max(np.abs(self.destination - current))
        # Never push past the planned goal to overcome servo deadband.
        if np.max(np.abs(self.destination - command)) <= 1 and self.settling is None:
            self.settling = now
        settled = self.settling is not None and now - self.settling >= 0.35
        if error <= 6 or settled:
            self.settling = None
            motion.stop(positions)
            if error > 6:
                if self.phase == 'PalmReturn':
                    self.result = 'return_short'
                    return None
                if error > 16 or error > 0.5 * np.max(np.abs(self.destination - self.home)):
                    self.result = 'no_progress'
                    return None
            if self.phase == 'PalmReturn':
                self.result = 'returned'
            else:
                self.phase, self.paused = 'PalmPause', now
            return dict(motion.goal)
        speed = min(driver.base_speed, math.radians(4))
        velocity = np.clip(5 * (self.destination - command) / TICKS, -speed, speed)
        goal = motion.step(velocity, positions, dt)
        for i, name in enumerate(driver.joints):
            lo, hi = sorted((command[i], self.destination[i]))
            goal[name] = motion.goal[name] = float(np.clip(goal[name], lo, hi))
        return goal
