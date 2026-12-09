"""Observer-led low-speed trials; monotonic seconds and speeds in m/s, no ROS I/O."""
from dataclasses import asdict, dataclass
import math
import random


@dataclass(frozen=True)
class Settings:
    mode: str = 'breakaway'
    speeds: tuple = (0.04, 0.08, 0.12, 0.16, 0.20)
    repeats: int = 1
    seed: int = 0
    max_speed: float = 0.30
    start_speed: float = 0.25
    observe_s: float = 3.0
    settle_s: float = 1.0
    hold_s: float = 3.0
    rest_s: float = 1.0
    rest_timeout_s: float = 10.0
    rest_speed: float = 0.005
    stopped_speed: float = 0.01
    max_distance_m: float = 5.0
    max_sample_gap_s: float = 0.15

    def __post_init__(self):
        if self.mode not in ('breakaway', 'smooth'):
            raise ValueError('mode must be breakaway or smooth')
        if type(self.repeats) is not int or self.repeats < 1 or type(self.seed) is not int:
            raise ValueError('repeats must be positive and seed must be an integer')
        for key, value in asdict(self).items():
            if key not in ('mode', 'speeds', 'repeats', 'seed'):
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f'{key} must be finite and positive')
        if (not self.speeds or len(set(self.speeds)) != len(self.speeds) or
                any(not math.isfinite(v) or not 0 < v <= self.max_speed for v in self.speeds)):
            raise ValueError('speeds must be distinct, positive and within max_speed')
        if self.start_speed > self.max_speed or self.rest_timeout_s <= self.rest_s:
            raise ValueError('invalid start speed or rest timeout')
        if self.mode == 'smooth' and (tuple(sorted(self.speeds, reverse=True)) != tuple(self.speeds)
                                     or self.start_speed <= self.speeds[0]):
            raise ValueError('smooth speeds must descend strictly below start_speed')


def diagnostics(samples, command, start, end, settings):
    """Time-weighted wheel-speed diagnostics, never an automatic observer grade.

    samples: (monotonic receipt time, unclipped signed wheel speed). No gap filling
    beyond max_sample_gap_s, duplicate stamps, or extrapolation past last sample.
    """
    spans = []
    for (t, v), (next_t, _) in zip(samples, samples[1:]):
        dt = min(next_t, end) - max(t, start)
        if dt > 0 and 0 < next_t-t <= settings.max_sample_gap_s:
            spans.append((dt, v))
    duration = sum(dt for dt, _ in spans)
    if not duration:
        return {'coverage': 0.0, 'mean_speed_mps': None, 'tracking_rmse_mps': None,
                'speed_std_mps': None, 'stopped_fraction': None}
    mean = sum(dt*v for dt, v in spans)/duration
    return {'coverage': min(1.0, duration/(end-start)), 'mean_speed_mps': mean,
            'tracking_rmse_mps': math.sqrt(sum(dt*(v-command)**2 for dt, v in spans)/duration),
            'speed_std_mps': math.sqrt(sum(dt*(v-mean)**2 for dt, v in spans)/duration),
            'stopped_fraction': sum(dt for dt, v in spans if abs(v) < settings.stopped_speed)/duration}


class Experiment:
    """Every start is explicit; feedback waits happen only after repeated zeros/rest.

    The ROS layer must call abort on lost required inputs and bound every command.
    """
    def __init__(self, settings):
        self.settings = settings
        self.state, self.command, self.reason = 'ready', 0.0, None
        self.results, self.pending, self.events = [], [], []
        self.samples = []
        self.distance = 0.0
        self.still_since = None
        self.since = 0.0
        self.index = 0
        self.sequence = 0
        if settings.mode == 'breakaway':
            self.schedule = list(settings.speeds)*settings.repeats
            random.Random(settings.seed).shuffle(self.schedule)
        else:
            self.schedule = [settings.start_speed]*settings.repeats

    def event(self, now, name, **details):
        self.events.append(dict(time_s=now, event=name, **details))

    def start(self, now):
        if self.state != 'ready':
            return False
        self.state, self.since, self.still_since = 'rest', now, None
        self.event(now, 'operator_start', sequence=self.sequence)
        return True

    def observe(self, now, speed):
        if not math.isfinite(speed) or (self.samples and now <= self.samples[-1][0]):
            self.abort(now, 'invalid or non-increasing telemetry')
            return
        if self.samples:
            dt = now-self.samples[-1][0]
            if dt <= self.settings.max_sample_gap_s:
                self.distance += dt*abs(speed)
            else:
                self.still_since = None
        self.samples.append((now, speed))
        if self.state != 'running' and len(self.samples) > 2:
            self.samples = self.samples[-2:]
        if abs(speed) <= self.settings.rest_speed:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None

    def abort(self, now, reason):
        if self.state not in ('aborting', 'aborted', 'done'):
            if self.state == 'running':
                self.event(now, 'interrupted_hold', speed_mps=self.command, start_s=self.since,
                           sequence=self.sequence, baseline=self.baseline, reason=reason)
            self.reason = reason
            self.command, self.state, self.since, self.still_since = 0.0, 'aborting', now, None
            self.event(now, 'abort', reason=reason)

    def begin_hold(self, now, speed, baseline=False):
        self.command, self.state, self.since = speed, 'running', now
        self.baseline = baseline
        self.event(now, 'hold_started', speed_mps=speed, baseline=baseline,
                   sequence=self.sequence)

    def finish_hold(self, now):
        s = self.settings
        start = self.since if s.mode == 'breakaway' else self.since+s.settle_s
        end = self.since+(s.observe_s if s.mode == 'breakaway' else s.settle_s+s.hold_s)
        result = dict(sequence=self.sequence, speed_mps=self.command, baseline=self.baseline,
                      start_s=self.since, measurement_start_s=start, end_s=end,
                      grade=None, note='', diagnostics=diagnostics(self.samples, self.command, start, end, s))
        self.results.append(result)
        self.pending.append(result)
        self.event(now, 'hold_finished', **result)

    def tick(self, now):
        s = self.settings
        at_rest = (self.still_since is not None and now-self.still_since >= s.rest_s and
                   bool(self.samples) and 0 <= now-self.samples[-1][0] < s.max_sample_gap_s)
        if self.state in ('ready', 'feedback', 'done', 'aborted'):
            return 0.0
        if self.distance >= s.max_distance_m:
            self.abort(now, 'wheel travel budget exhausted; reposition and use a new run')
        if self.state == 'rest':
            if now-self.since > s.rest_timeout_s:
                self.abort(now, 'initial rest not confirmed')
            elif at_rest:
                self.index = 0
                self.begin_hold(now, self.schedule[self.sequence], baseline=s.mode == 'smooth')
        elif self.state == 'running':
            duration = s.observe_s if s.mode == 'breakaway' else s.settle_s+s.hold_s
            if now-self.since >= duration:
                self.finish_hold(now)
                if s.mode == 'smooth' and self.index < len(s.speeds):
                    self.begin_hold(now, s.speeds[self.index])
                    self.index += 1
                else:
                    self.command, self.state, self.since, self.still_since = 0.0, 'stopping', now, None
        elif self.state in ('stopping', 'aborting'):
            if at_rest:
                self.state = 'feedback' if self.state == 'stopping' else 'aborted'
                self.event(now, 'rest_confirmed', state=self.state)
            elif now-self.since > s.rest_timeout_s:
                self.reason = self.reason or 'return to rest not confirmed; use physical emergency stop'
                self.state = 'aborted'
                self.event(now, 'rest_unconfirmed', reason=self.reason)
        return self.command

    def feedback(self, now, grade, note=''):
        allowed = ('moved', 'no_movement', 'unsure') if self.settings.mode == 'breakaway' else (
            'smooth', 'jerky', 'intermittent', 'stalled', 'unsure')
        if self.state != 'feedback' or grade not in allowed:
            return False
        result = self.pending.pop(0)
        result.update(grade=grade, note=note)
        self.event(now, 'operator_feedback', sequence=result['sequence'], speed_mps=result['speed_mps'],
                   baseline=result['baseline'], grade=grade, note=note)
        if not self.pending:
            self.sequence += 1
            self.state = 'done' if self.sequence == len(self.schedule) else 'ready'
        return True

    def summary(self):
        s = self.settings
        rows = []
        for speed in sorted(s.speeds):
            trials = [r for r in self.results if not r['baseline'] and r['speed_mps'] == speed]
            # A descending sweep is interpretable only with a smooth baseline.
            valid_sequences = {r['sequence'] for r in self.results if r['baseline'] and r['grade'] == 'smooth'}
            def continuous_before(trial):
                earlier = self.results[:self.results.index(trial)]
                return not any(r['sequence'] == trial['sequence'] and not r['baseline'] and
                               r['grade'] not in ('smooth', 'jerky') for r in earlier)
            eligible = [r for r in trials if r['grade'] not in (None, 'unsure') and
                        (s.mode == 'breakaway' or (r['sequence'] in valid_sequences and continuous_before(r)))]
            success = 'moved' if s.mode == 'breakaway' else 'smooth'
            count = sum(r['grade'] == success for r in eligible)
            rows.append(dict(speed_mps=speed, completed=len(trials), eligible=len(eligible),
                             successes=count, unsure=sum(r['grade'] == 'unsure' for r in trials),
                             missing_feedback=sum(r['grade'] is None for r in trials)))
        passing = [r['speed_mps'] for r in rows if r['eligible'] >= s.repeats and
                   r['successes'] == r['eligible']]
        transitions = []
        if s.mode == 'smooth':
            for sequence in sorted({r['sequence'] for r in self.results}):
                sweep = [r for r in self.results if r['sequence'] == sequence]
                last_smooth = None
                first_loss = None
                if sweep[0]['grade'] == 'smooth':
                    for r in sweep:
                        if r['grade'] == 'smooth':
                            last_smooth = r['speed_mps']
                        else:
                            first_loss = {'speed_mps': r['speed_mps'], 'grade': r['grade']}
                            break
                transitions.append(dict(sequence=sequence, baseline_grade=sweep[0]['grade'],
                                        last_smooth_before_loss_mps=last_smooth, first_loss=first_loss))
        notes = [event for event in self.events if event['event'] == 'operator_note']
        return dict(state=self.state, abort_reason=self.reason, wheel_travel_m=self.distance,
                    operator_notes=notes,
                    by_speed=rows, smooth_transitions=transitions,
                    lowest_all_successful_tested_command_mps=min(passing) if passing else None,
                    interpretation='Observer grades; exploratory tested commands, not a guaranteed threshold',
                    settings=asdict(s), trials=self.results)
