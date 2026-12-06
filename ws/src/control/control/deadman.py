"""Joystick deadman: drive only while a button is held on a fresh /joy message."""

import math
import time

JOY_TIMEOUT = 0.5   # s without a /joy message: the button counts as released


class Deadman:
    """Whether the deadman button is held, from /joy button arrays and when they arrived.

    The clock is local and monotonic, not the ROS clock: /clock does not run on the car, and with
    use_sim_time (follow_the_gap.launch.py's default) a ROS-clock timeout would never expire.
    joy_node must publish at more than 1 / JOY_TIMEOUT Hz while the button is held (autorepeat_rate)."""

    def __init__(self, button, timeout=JOY_TIMEOUT, clock=time.monotonic):
        if isinstance(button, bool) or not isinstance(button, int) or button < 0:
            raise ValueError(f'deadman_button must be an integer >= 0, got {button!r}')
        self.button = button
        self.timeout = timeout
        self.clock = clock
        self.pressed = False
        self.n_buttons = 0
        self.last_joy = -math.inf

    def update(self, buttons):
        """Record one /joy message's buttons, arriving now."""
        self.n_buttons = len(buttons)
        self.pressed = self.button < self.n_buttons and bool(buttons[self.button])
        self.last_joy = self.clock()

    def why_not_held(self):
        """None while the button is held on a fresh /joy message, else the reason, for the log."""
        age = self.clock() - self.last_joy
        if math.isinf(age):
            return 'no /joy yet'
        if age > self.timeout:
            return f'no /joy for {age:.1f} s'
        if self.button >= self.n_buttons:
            return f'the joystick has no button {self.button} ({self.n_buttons} buttons)'
        if not self.pressed:
            return f'button {self.button} released'
        return None
