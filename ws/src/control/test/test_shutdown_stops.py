"""control.shutdown_stops: the length of the stop burst at shutdown."""
import pytest

from control.shutdown_stops import STOP_PERIOD, SHUTDOWN_STOP_SECONDS, shutdown_stop_count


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
