"""control.shutdown_stops: the length of the stop burst at shutdown."""
import os
import signal

import pytest

from control.shutdown_stops import STOP_PERIOD, SHUTDOWN_STOP_SECONDS, shutdown_stop_count, stop_burst


def test_default_burst_is_three_seconds_at_20_hz():
    assert shutdown_stop_count() == 60
    assert shutdown_stop_count() * STOP_PERIOD == pytest.approx(SHUTDOWN_STOP_SECONDS)


def test_count_follows_the_arguments_and_is_at_least_one():
    assert shutdown_stop_count(1.0, 0.1) == 10
    assert shutdown_stop_count(0.01, 0.05) == 1


@pytest.mark.parametrize('seconds, period', [(0.0, 0.05), (-1.0, 0.05), (3.0, 0.0), (3.0, -0.05)])
def test_non_positive_values_are_refused(seconds, period):
    with pytest.raises(ValueError):
        shutdown_stop_count(seconds, period)


def test_a_second_sigint_does_not_cut_the_burst_short():
    calls = []

    def stop():
        calls.append(1)
        if len(calls) == 2:
            os.kill(os.getpid(), signal.SIGINT)   # a second Ctrl-C in the middle of the burst

    before = signal.getsignal(signal.SIGINT)
    stop_burst(stop, count=5, sleep=lambda _: None)
    assert len(calls) == 5
    assert signal.getsignal(signal.SIGINT) is before   # the handler is back
