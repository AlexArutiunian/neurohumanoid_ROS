"""One short, non-contact greeting, bounded in Cartesian and joint space."""

import math
from collections import Counter

import numpy as np

from .palm_ik import ARM, MIN_GAP, TICKS, PalmIK, bounded_step, tool_pose
from .visual_servo import BoundedMotion

MAX_AGE = 0.32


def reach_goal(driver, xyz):
    """Project a small step along the observed ray onto the allowed SO101 joints."""
    motion = driver.motion
    tip, basis, axes = tool_pose(driver, driver.positions)
    ray = basis @ xyz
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
    delta = bounded_step(jac, direction * length, lo, hi, 0.06)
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
        self.recheck = 0
        self.ik = self.control = None
        self.settling = None
        self.last_status = 'no_frame'
        self.observations = Counter()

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
        if waiting:
            reason = target.status
            if reason == 'ok' and not valid:
                reason = 'range' if not 0.36 <= point[2] <= 1.1 else 'off_center_or_stale'
            self.observations[reason] += 1
        # On one missed detection brake immediately. Never coast on the old ray.
        if (
            not waiting
            and not self.recheck
            and not target.valid
            and target.status
            in ('absent', 'no_depth', 'uncertain', 'clipped', 'too_small', 'unstable_depth', 'invalid_size')
        ):
            if self.flipped == target.flipped and (point[2] == 0 or 0.32 <= point[2] <= 1.1):
                self.missing = True
                return
        gap = now - self.received > MAX_AGE or captured - self.good_stamp > MAX_AGE
        if self.phase == 'PalmPause' and gap and not self.missing:
            self.recheck = 3
        if valid and self.ik is not None:
            current_target = self.ik.world(self.ik.driver.positions, point)
            if (
                np.linalg.norm(point - self.ik.tip_camera) < MIN_GAP
                or np.linalg.norm(current_target - self.ik.target) > 0.045
            ):
                self.result = 'palm_moved'
                return
        if not valid or (
            self.samples
            and (
                self.flipped != target.flipped
                or (gap and not self.recheck)
                or (self.ik is None and np.linalg.norm(point - self.samples[0]) > (0.05 if waiting else 0.14))
                or (self.recheck and np.linalg.norm(point - self.pause_point) > 0.05)
            )
        ):
            self.samples.clear()
            if not waiting:
                self.result = 'hand_lost'
            return
        self.missing = False
        self.received, self.good_stamp, self.flipped = now, captured, target.flipped
        self.last_point = point
        if self.recheck:
            self.recheck -= 1
        if waiting:
            self.samples.append(point)

    def advance(self, driver, now, stamp, dt):
        """Return a bounded joint goal, or None while waiting or after stopping."""
        positions, motion = driver.positions, driver.motion
        if self.result:
            return None
        if now - self.started > (13.5 if self.ik else 7.5):
            self.result = 'timeout'
            return None
        if self.phase == 'PalmWait':
            if now - self.started > 3.0:
                if self.observations:
                    self.last_status = ','.join(f'{k}={v}' for k, v in self.observations.items())
                self.result = 'wave_only'
                return None
            if len(self.samples) < 3:
                return None
            point = np.median(self.samples, axis=0)
            profile = getattr(driver, 'palm_profile', None)
            self.joints = driver.joints
            if profile is not None:
                self.ik = PalmIK(driver, profile)
                self.joints = ARM
                delta = self.ik.plan(point)
            else:
                delta = reach_goal(driver, point)
            if delta is None:
                self.result = 'unreachable'
                return None
            if self.ik:
                bounds = dict(motion.bounds, **self.ik.bounds)
                self.control = BoundedMotion(
                    ARM,
                    bounds,
                    driver.base_speed,
                    motion.acceleration,
                    None,
                    max_following_error_ticks=min(22, motion.following),
                )
                self.control.reset(positions)
                for name in ('wrist_roll', 'gripper'):
                    self.control.anchor[name] = motion.anchor[name]
            self.home = np.array([positions[n] for n in self.joints], dtype=float)
            self.destination = self.home + delta
            self.phase = 'PalmReach'
            motion.stop(positions)
        if self.control:
            motion = self.control
            if any(not self.ik.bounds[n][0] <= positions[n] <= self.ik.bounds[n][1] for n in ARM):
                self.result = 'joint_limit'
                return None
        # A delivery gap while already stationary can be rechecked, never during motion.
        if self.phase == 'PalmPause':
            if now - self.paused > 1.2:
                self.result = 'hand_lost'
                self.last_status = 'pause_timeout_' + self.last_status
                return None
            if not self.missing and (stamp - self.good_stamp > MAX_AGE or now - self.received > MAX_AGE):
                self.recheck = 3
            if self.recheck:
                return None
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
        current = np.array([positions[n] for n in self.joints])
        command = np.array([motion.goal[n] for n in self.joints])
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
                self.pause_point = self.last_point
            return dict(motion.goal)
        speed = min(driver.base_speed, math.radians(4))
        velocity = 5 * (self.destination - command) / TICKS
        if self.control:
            # Synchronized axes follow the same joint-space segment checked by IK.
            velocity *= speed / max(speed, np.max(np.abs(velocity)))
        else:
            velocity = np.clip(velocity, -speed, speed)
        goal = motion.step(velocity, positions, dt)
        for i, name in enumerate(self.joints):
            lo, hi = sorted((command[i], self.destination[i]))
            goal[name] = motion.goal[name] = float(np.clip(goal[name], lo, hi))
        return goal
