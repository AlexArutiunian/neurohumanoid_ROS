"""One bounded wrist rotation at a time, in encoder ticks."""

import math

ROLL = 'wrist_roll'
WAVE_TIMEOUT = 32.0  # Standard profile and manual recovery
FAST_TIMEOUT = 3.0
RETURN_GRACE = 1.5
AMPLITUDE = round(30 * 4096 / 360)


class WristGesture:
    def __init__(
        self,
        offsets,
        start,
        bounds,
        speed,
        acceleration,
        following,
        now,
        *,
        return_to=None,
        fast=False,
        neutral=None,
    ):
        self.palm = None
        self.origin = (start if neutral is None else neutral) if return_to is None else return_to
        if return_to is None and list(offsets) == [30, -30, 0]:
            if abs(self.origin - start) > AMPLITUDE:
                raise ValueError('wrist too far from neutral for ArmHello')
            self.targets = [start + AMPLITUDE, start - AMPLITUDE, self.origin]
        elif return_to is not None and not offsets and abs(return_to - start) <= 2 * AMPLITUDE + 10:
            self.targets = [return_to]
        else:
            raise ValueError('unsupported wrist motion')
        if not all(bounds[0] <= t <= bounds[1] for t in [start, *self.targets]):
            raise ValueError('insufficient wrist travel for ArmHello')
        self.fast = fast and return_to is None
        if self.fast:
            speed, acceleration = math.radians(72), math.radians(320)
        self.timeout = FAST_TIMEOUT if self.fast else WAVE_TIMEOUT
        self.speed = speed * 4096 / math.tau
        self.acceleration = acceleration * 4096 / math.tau
        if return_to is None and 4 * AMPLITUDE / self.speed + 3 * self.speed / self.acceleration > 17:
            raise ValueError('motion profile too slow for ArmHello')
        self.goal = self.sent = self.previous = start
        self.following = following
        self.velocity = self.settled = 0
        self.started = self.last_progress = now
        self.best = math.inf

    def step(self, measured, dt, now):
        target = self.targets[0]
        error = abs(target - measured)
        if error < self.best - 2:
            self.best, self.last_progress = error, now
        if now - self.last_progress > 1.5 or now - self.started >= self.timeout:
            reason = 'stalled' if now - self.last_progress > 1.5 else 'timed out'
            raise RuntimeError(f'ArmHello: wrist {reason}, pos={measured}, target={target}, origin={self.origin}')
        if abs(self.sent - measured) > self.following + 1:
            raise RuntimeError('ArmHello: wrist following error')
        if self.fast:
            dt = min(dt, 0.03, max(0.0, now - self.started))
        distance = abs(target - self.goal)
        if distance:
            self.velocity = min(
                self.velocity + self.acceleration * dt, self.speed, math.sqrt(2 * self.acceleration * distance)
            )
            delta = math.copysign(min(distance, self.velocity * dt), target - self.goal)
            self.goal = min(measured + self.following, max(measured - self.following, self.goal + delta))
            # When the servo lags, let it follow the last command between updates.
            if (
                self.goal == target
                or abs(self.sent - measured) < self.following / 2
                or abs(self.goal - self.sent) >= 10
            ):
                self.sent = self.goal
        else:
            stable = error <= 10 and abs(measured - self.previous) <= 1
            self.settled = self.settled + 1 if stable else 0
            if self.settled >= 3:
                self.targets.pop(0)
                if self.fast and len(self.targets) == 1:
                    # Only the verified return leg may use the extra time.
                    self.timeout += RETURN_GRACE
                self.best, self.velocity, self.settled = math.inf, 0, 0
                self.last_progress = now
        self.previous = measured
        return self.sent
