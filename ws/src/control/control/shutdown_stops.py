"""How long a controller keeps publishing stops when it is shut down (Ctrl-C), independent of ROS."""

SHUTDOWN_STOP_SECONDS = 3.0   # the adapter and the VESC only brake on a steady stream of zeros
STOP_PERIOD = 0.05            # s, 20 Hz


def shutdown_stop_count(seconds=SHUTDOWN_STOP_SECONDS, period=STOP_PERIOD):
    """Number of stop commands to send, one per period, to cover seconds (at least one)."""
    if not (seconds > 0.0 and period > 0.0):
        raise ValueError('seconds and period must be positive')
    return max(1, round(seconds / period))
