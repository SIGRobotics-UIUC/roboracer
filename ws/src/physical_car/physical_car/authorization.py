"""Monotonic-time arbitration; no ROS or actuator side effects."""
import math


class Authorization:
    def __init__(self, speed_limit=0.5, steering_limit=0.21,
                 joy_timeout=0.2, command_timeout=0.2):
        if not all(math.isfinite(v) and v > 0 for v in
                   (speed_limit, steering_limit, joy_timeout, command_timeout)):
            raise ValueError('limits and timeouts must be finite and positive')
        self.speed_limit, self.steering_limit = speed_limit, steering_limit
        self.joy_timeout, self.command_timeout = joy_timeout, command_timeout
        self.joy = self.auto = None

    def joystick(self, axes, buttons, now):
        self.joy = None
        if (len(axes) < 4 or len(buttons) < 6 or
                any(not math.isfinite(x) or abs(x) > 1 for x in axes) or
                any(b not in (0, 1) for b in buttons)):
            return
        # Exactly one authorized button; simultaneous and unrelated buttons stop.
        mode = 'manual' if buttons[4] == 1 else 'auto'
        if sum(buttons) != 1 or not (buttons[4] or buttons[5]):
            return
        self.joy = (now, mode, -5.0 * axes[1], 0.34 * axes[3])

    def autonomous(self, speed, steering, now, valid=True):
        self.auto = ((now, speed, steering) if valid and speed >= 0 and
                     all(math.isfinite(v) for v in (speed, steering)) else None)

    def output(self, now):
        if self.joy is None or not 0 <= now - self.joy[0] < self.joy_timeout:
            return 0.0, 0.0
        _, mode, speed, steering = self.joy
        if mode == 'auto':
            if self.auto is None or not 0 <= now - self.auto[0] < self.command_timeout:
                return 0.0, 0.0
            _, speed, steering = self.auto
        return (max(-self.speed_limit, min(self.speed_limit, speed)),
                max(-self.steering_limit, min(self.steering_limit, steering)))

    def stop(self):
        self.joy = self.auto = None
