"""Segment solver process handling (planning/segment_solver.py): host-runnable, with a fake child process."""
import time

import pytest

from planning import segment_solver
from planning.segment_solver import Solver


class FakeProc:
    def __init__(self, args, stdin=None, stdout=None, stderr=None, text=None):
        self.args, self.killed = args, False

    def poll(self):
        return -9 if self.killed else None

    def kill(self):
        self.killed = True


class FakeLog:
    def __init__(self):
        self.errors = []

    def error(self, msg):
        self.errors.append(msg)


@pytest.fixture
def procs(monkeypatch):
    made = []

    def popen(args, **kwargs):
        p = FakeProc(args, **kwargs)
        made.append(p)
        return p

    monkeypatch.setattr(segment_solver.subprocess, 'Popen', popen)
    return made


@pytest.fixture
def solver(tmp_path, procs):
    log = FakeLog()
    s = Solver(log, '/opt/tum/python', '/opt/driver/tum_segment.py', restart_after=300, solve_timeout=5.0,
               log_path=str(tmp_path / 'solver.log'))
    return s


def test_a_solver_runs_its_interpreter_and_driver_in_serve_mode(solver, procs):
    solver.start()
    assert procs[-1].args == ['/opt/tum/python', '-I', '/opt/driver/tum_segment.py', '--serve']


def test_a_restart_closes_the_old_log_handle(solver):
    solver.start()
    first = solver.err
    solver.start()
    assert first.closed and not solver.err.closed


def test_close_kills_the_process_and_closes_the_log(solver):
    solver.start()
    proc, err = solver.proc, solver.err
    solver.close()
    assert proc.killed and err.closed


def test_a_solve_past_the_timeout_is_killed_and_logged(solver, procs):
    solver.start()
    solver.answered = 1   # warm: the watchdog is armed
    solver.busy, solver.since = True, time.monotonic() - 6.0
    assert solver.watchdog() is True
    assert procs[-1].killed
    assert 'hung' in solver.log.errors[-1]


def test_a_solve_within_the_timeout_is_left_alone(solver, procs):
    solver.start()
    solver.busy, solver.since = True, time.monotonic() - 1.0
    assert solver.watchdog() is False
    assert not procs[-1].killed


def test_an_idle_solver_is_not_killed(solver, procs):
    solver.start()
    solver.busy, solver.since = False, time.monotonic() - 60.0
    assert solver.watchdog() is False
    assert not procs[-1].killed


def test_a_process_already_dead_is_not_killed_again(solver, procs):
    solver.start()
    solver.busy, solver.since = True, time.monotonic() - 60.0
    procs[-1].killed = True
    assert solver.watchdog() is False
    assert solver.log.errors == []


def test_a_cold_first_solve_is_not_killed_within_the_cold_timeout(solver, procs):
    solver.start()   # the process has not answered yet: its first solve builds the solvers
    solver.busy, solver.since = True, time.monotonic() - 100.0
    assert solver.watchdog() is False
    assert not procs[-1].killed


def test_a_cold_hang_is_killed_after_the_cold_timeout(solver, procs):
    solver.start()   # no answer ever: the cold ceiling still ends it
    solver.busy, solver.since = True, time.monotonic() - 400.0
    assert solver.watchdog() is True
    assert procs[-1].killed


def test_a_hang_after_the_first_answer_is_killed(solver, procs):
    solver.start()
    solver.answered = 1
    solver.busy, solver.since = True, time.monotonic() - 100.0
    assert solver.watchdog() is True
    assert procs[-1].killed


def test_a_restarted_process_is_cold_again(solver, procs):
    solver.start()
    solver.answered = 5
    solver.start()   # a restart: the fresh process builds its solvers again
    assert solver.answered == 0
