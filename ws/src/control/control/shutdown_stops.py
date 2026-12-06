"""How long a controller keeps publishing stops when it is shut down (Ctrl-C), independent of ROS."""
import signal
import time

SHUTDOWN_STOP_SECONDS = 3.0   # the sim adapter only brakes on a steady stream of zeros (the car VESC and mux: not checked)
STOP_PERIOD = 0.05            # s, 20 Hz


def shutdown_stop_count(seconds=SHUTDOWN_STOP_SECONDS, period=STOP_PERIOD):
    """Number of stop commands to send, one per period, to cover seconds (at least one)."""
    if not (seconds > 0.0 and period > 0.0):
        raise ValueError('seconds and period must be positive')
    return max(1, round(seconds / period))


def stop_burst(stop, count=None, period=STOP_PERIOD, sleep=time.sleep):
    """Call stop() count times, one per period, with SIGINT ignored: a second Ctrl-C must not cut the burst short."""
    count = shutdown_stop_count() if count is None else count
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        for _ in range(count):
            stop()
            sleep(period)
    finally:
        signal.signal(signal.SIGINT, previous)
