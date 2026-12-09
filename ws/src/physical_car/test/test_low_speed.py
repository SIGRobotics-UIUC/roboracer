"""Deterministic experiment/observer checks; no ROS graph or actuators."""
from dataclasses import replace
import math
import pytest

from physical_car.low_speed import Settings, Experiment, diagnostics


def settings(**kwargs):
    return replace(Settings(), speeds=(0.1,), repeats=1, rest_s=0.1,
                   observe_s=0.3, settle_s=0.1, hold_s=0.2, **kwargs)


def advance(e, begin, end, speed=0.0):
    t = begin
    while t < end-1e-8:
        e.observe(t, speed)
        e.tick(t)
        t = round(t+0.02, 8)


@pytest.mark.parametrize('changes', [dict(speeds=(0.,)), dict(speeds=(math.nan,)),
                                    dict(max_speed=math.inf), dict(repeats=0),
                                    dict(mode='other'), dict(mode='smooth', speeds=(0.1, 0.2)),
                                    dict(mode='smooth', start_speed=0.1), dict(speeds=(0.1, 0.1))])
def test_invalid_settings(changes):
    with pytest.raises(ValueError):
        replace(Settings(), **changes)


def test_breakaway_returns_to_rest_before_feedback_and_next_start():
    e = Experiment(settings())
    assert e.tick(0) == 0 and e.state == 'ready'
    assert not e.feedback(0, 'moved')
    assert e.start(0)
    advance(e, 0, 0.14)
    assert e.state == 'running' and e.command == 0.1
    advance(e, 0.14, 0.44, speed=0.08)
    assert e.state == 'stopping' and e.command == 0
    assert not e.feedback(0.44, 'moved')
    advance(e, 0.44, 0.58)
    assert e.state == 'feedback' and not e.start(0.58)
    assert e.feedback(0.58, 'moved', 'car translated, slight initial twitch')
    assert e.state == 'done'
    assert e.summary()['lowest_all_successful_tested_command_mps'] == 0.1


def test_smooth_sweep_never_restarts_between_holds_and_uses_human_grade():
    e = Experiment(settings(mode='smooth'))
    e.start(0)
    advance(e, 0, 0.14)
    advance(e, 0.14, 0.44, speed=0.25)
    assert e.state == 'running' and e.command == 0.1
    advance(e, 0.44, 0.76, speed=0.1)
    assert e.state == 'stopping'
    advance(e, 0.76, 0.90)
    assert e.state == 'feedback' and len(e.pending) == 2
    assert e.feedback(0.9, 'smooth')  # baseline
    assert e.feedback(0.91, 'jerky')  # observer outranks perfect telemetry
    assert e.results[-1]['diagnostics']['tracking_rmse_mps'] == pytest.approx(0)
    assert e.summary()['lowest_all_successful_tested_command_mps'] is None


def test_bad_baseline_excludes_smooth_sweep_from_threshold():
    e = Experiment(settings(mode='smooth'))
    e.state = 'feedback'
    e.results = [dict(sequence=0, speed_mps=.25, baseline=True, grade=None),
                 dict(sequence=0, speed_mps=.1, baseline=False, grade=None)]
    e.pending = list(e.results)
    e.feedback(0, 'jerky')
    e.feedback(1, 'smooth')
    assert e.summary()['by_speed'][0]['eligible'] == 0


def test_holds_after_intermittent_motion_cannot_establish_sustaining_threshold():
    e = Experiment(replace(Settings(), mode='smooth', speeds=(.2, .1)))
    e.results = [dict(sequence=0, speed_mps=.25, baseline=True, grade='smooth'),
                 dict(sequence=0, speed_mps=.2, baseline=False, grade='intermittent'),
                 dict(sequence=0, speed_mps=.1, baseline=False, grade='smooth')]
    summary = e.summary()
    assert summary['by_speed'][0]['eligible'] == 0
    assert summary['smooth_transitions'][0]['last_smooth_before_loss_mps'] == .25
    assert summary['smooth_transitions'][0]['first_loss']['speed_mps'] == .2


def test_interrupted_hold_and_operator_note_are_retained_without_counting_failure():
    e = Experiment(settings())
    e.begin_hold(0, .1)
    e.abort(.1, 'operator stop')
    e.event(.2, 'operator_note', note='car was jerky before stop')
    assert e.events[1]['event'] == 'interrupted_hold'
    assert e.events[1]['speed_mps'] == .1
    summary = e.summary()
    assert summary['by_speed'][0]['eligible'] == 0
    assert summary['operator_notes'][0]['note'] == 'car was jerky before stop'


def test_randomization_is_repeatable_and_unsure_is_not_a_failure():
    s = replace(Settings(), speeds=(.1, .2), repeats=4)
    a, b = Experiment(s), Experiment(s)
    assert a.schedule == b.schedule and a.schedule.count(.1) == 4
    a.results = [dict(sequence=0, speed_mps=.1, baseline=False, grade='unsure')]
    row = a.summary()['by_speed'][0]
    assert row['eligible'] == 0 and row['unsure'] == 1
    assert a.summary()['lowest_all_successful_tested_command_mps'] is None


def test_missing_samples_cannot_confirm_rest_even_during_abort():
    e = Experiment(settings())
    e.start(0)
    e.observe(0, 0)
    e.tick(1)
    assert e.state == 'rest' and e.command == 0
    e.abort(1, 'telemetry lost')
    e.observe(1.01, 0)
    e.tick(2)
    assert e.state == 'aborting'
    e.tick(12)
    assert e.state == 'aborted' and e.command == 0
    assert e.events[-1]['event'] == 'rest_unconfirmed'


def test_nonfinite_out_of_order_travel_and_no_automatic_resume():
    e = Experiment(settings(max_distance_m=.001))
    e.start(0)
    e.observe(0, 0)
    e.observe(.1, .1)
    assert e.tick(.1) == 0 and e.state == 'aborting'
    advance(e, .12, .28)
    assert e.state == 'aborted' and not e.start(.3)
    for samples in ([(0, 0), (0, 0)], [(0, math.nan)]):
        x = Experiment(settings())
        for t, v in samples:
            x.observe(t, v)
        assert x.reason and x.command == 0


def test_diagnostics_preserve_stops_and_do_not_fill_dropouts():
    s = settings()
    samples = [(i*.02, .1 if i % 2 else 0) for i in range(51)]
    result = diagnostics(samples, .1, .2, .8, s)
    assert result['coverage'] == pytest.approx(1)
    assert result['mean_speed_mps'] == pytest.approx(.05)
    assert result['stopped_fraction'] == pytest.approx(.5)
    assert result['speed_std_mps'] == pytest.approx(.05)
    missing = diagnostics([(0, 0), (1, .1)], .1, 0, 1, s)
    assert missing['coverage'] == 0 and missing['tracking_rmse_mps'] is None
