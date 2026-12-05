"""The segment planner's solver processes: tum_segment.py --serve, one request at a time, restarted when stuck.

Each Solver is one child process (the TUM venv) on its own thread: a request goes in, a response comes back. A
process is restarted when it died, after restart_after solves (its solvers keep a solver per window length), and
when one solve runs past solve_timeout s (a hang: killed, so that solve returns an error and the next starts
a fresh process). No ROS imports here, so this is tested on the host with a fake process.
"""
import json
import queue
import subprocess
import threading
import time

SOLVE_TIMEOUT = 60.0   # s: a hang, once the process has answered (its first solve is cold, see watchdog)
COLD_TIMEOUT = 300.0   # s: a hang in a cold process's first solve: far above a cold solve, so it still ends
LOG_PATH = '/tmp/segment_solver.log'


class Solver:
    """tum_segment.py --serve in the TUM venv: one request at a time, on a thread."""

    def __init__(self, log, tum_python, driver, restart_after, solve_timeout=SOLVE_TIMEOUT, log_path=LOG_PATH,
                 cold_timeout=COLD_TIMEOUT):
        self.log, self.tum_python, self.driver = log, tum_python, driver
        self.restart_after, self.solve_timeout, self.log_path = restart_after, solve_timeout, log_path
        self.cold_timeout = cold_timeout
        self.proc, self.count, self.err, self.since = None, 0, None, 0.0
        self.answered = 0          # responses from the current process: 0 = still cold (no watchdog yet)
        self.jobs, self.done = queue.Queue(), queue.Queue()
        self.busy = False
        threading.Thread(target=self.run, daemon=True).start()

    def start(self):
        if self.err is not None:   # one log handle for the process, not one more per restart
            self.err.close()
        self.err = open(self.log_path, 'a')
        self.proc = subprocess.Popen([self.tum_python, '-I', self.driver, '--serve'], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=self.err, text=True)
        self.count, self.answered = 0, 0

    def run(self):
        while True:
            tag, req = self.jobs.get()
            try:
                if self.proc is None or self.proc.poll() is not None or self.count >= self.restart_after:
                    if self.proc is not None:
                        self.proc.kill()
                    self.start()
                self.proc.stdin.write(json.dumps(req) + '\n')
                self.proc.stdin.flush()
                line = self.proc.stdout.readline()
                self.count += 1
                self.answered += 1
                resp = json.loads(line) if line else {'error': 'the solver process ended'}
            except (OSError, ValueError) as e:
                resp = {'error': str(e)}
            self.done.put((tag, resp))

    def submit(self, tag, req):
        self.busy, self.since = True, time.monotonic()
        self.jobs.put((tag, req))

    def watchdog(self):
        """A solve running too long: the process is killed, its readline ends, that solve reports an error and the
        next one starts a fresh process. Returns True when it killed one.

        A warm process: solve_timeout. A cold one (no answer yet: its first solve builds the solvers, seconds on the
        car's machine) gets the longer cold_timeout, so a cold hang still ends and a cold solve is not killed."""
        if not self.busy or self.proc is None or self.proc.poll() is not None:
            return False
        limit = self.solve_timeout if self.answered else self.cold_timeout
        if time.monotonic() - self.since <= limit:
            return False
        self.log.error(f'solver hung for over {limit:.0f} s ({"warm" if self.answered else "cold"}): killed, '
                       'restarting it')
        self.proc.kill()
        return True

    def close(self):
        if self.proc is not None:
            self.proc.kill()
        if self.err is not None:
            self.err.close()
