"""Debounce follow-the-gap's stops and smooth its commands, so one noisy scan cannot stop the car or swing its
steering. All limits are per scan (40 Hz on the car's Hokuyo)."""

import math


class CommandFilter:
    """Turns each scan's decision (a steering target, or blocked) into the (speed, steering) to publish.

    blocked_scans_to_stop: consecutive blocked scans until speed 0. Meanwhile the steering is held and the
        speed ramps down linearly, reaching 0 on the last of them, so a lasting blockage still stops in time.
        Once stopped by a blocked path it stays stopped until as many consecutive clear scans.
    speed_step: the largest speed increase per scan (m/s); decreases are immediate.
    steering_alpha: low-pass weight of each new steering target (1: none, the default).
    max_steering_step: the largest steering change per scan (rad): 0.3, so one scan cannot reach the 0.524 lock.
        In the lap sim, tighter limits (0.1-0.2, or a low-pass) cost the car 2-6 cm of wall clearance."""

    def __init__(self, blocked_scans_to_stop=4, speed_step=0.05, steering_alpha=1.0, max_steering_step=0.3):
        if isinstance(blocked_scans_to_stop, bool) or not isinstance(blocked_scans_to_stop, int) \
                or blocked_scans_to_stop < 1:
            raise ValueError(f'blocked_scans_to_stop must be an integer >= 1, got {blocked_scans_to_stop!r}')
        if not speed_step > 0:   # NaN fails too
            raise ValueError(f'speed_step must be > 0, got {speed_step!r}')
        if not 0 < steering_alpha <= 1:
            raise ValueError(f'steering_alpha must be in (0, 1], got {steering_alpha!r}')
        if not max_steering_step > 0:
            raise ValueError(f'max_steering_step must be > 0, got {max_steering_step!r}')
        self.blocked_scans_to_stop = blocked_scans_to_stop
        self.speed_step = speed_step
        self.steering_alpha = steering_alpha
        self.max_steering_step = max_steering_step
        self.blocked = 0          # consecutive blocked scans
        self.clear = 0            # consecutive clear scans
        self.halted = False       # stopped by a blocked path: wait for blocked_scans_to_stop clear scans
        self.speed = 0.0          # the last command, the base for the next one's limits
        self.steering = 0.0

    def update(self, steering_target, max_speed):
        """One scan: steering_target is None when no gap is free ahead. max_speed is the speed to drive at
        (0 to stop now: deadman released, or blind). Returns the (speed, steering) to publish."""
        if steering_target is None:
            self.blocked += 1
            self.clear = 0
            ramp = max(0.0, 1.0 - self.blocked / self.blocked_scans_to_stop)
            self.speed = min(self.speed, max_speed * ramp)
            self.halted = self.halted or self.speed == 0.0
        else:
            self.blocked = 0
            self.clear += 1
            if self.halted and self.clear >= self.blocked_scans_to_stop:
                self.halted = False
            self.speed = 0.0 if self.halted else min(max_speed, self.speed + self.speed_step)
            self.steering = self._smooth(steering_target)
        return self.speed, self.steering

    def _smooth(self, target):
        change = self.steering_alpha * (target - self.steering)
        return self.steering + math.copysign(min(abs(change), self.max_steering_step), change)
