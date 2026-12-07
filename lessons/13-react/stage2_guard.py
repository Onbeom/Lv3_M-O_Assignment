"""Stage-2 orbit run guard (Lv3 L3-14 C7). Pure Python, no ROS.

- Rest: a new run is refused until >= 60 s (wall clock) after the previous run in the same log ended.
- Per run: arm joint2/joint3 |present current| (mA, overlay v2 /joint_states effort) is recorded (median, max).
- Stop: rolling median over 2 s of |j2| or |j3| > 1.15 x baseline -> stop reason. Baseline = j2/j3 median of the
  FIRST run in the log; for that first run, the median of its own first 2 s.
Log: one JSON line per run (append only). Use one log per capture day; never edit it by hand.
"""
import json
import math
import statistics
import time
from pathlib import Path

REST_S = 60.
RISE = 1.15
WINDOW_S = 2.
ARM_CURRENT_JOINTS = ('joint2', 'joint3')


def _median(xs):
    return float(statistics.median(xs)) if xs else None


class Stage2Guard:
    def __init__(self, log_path, rest_s=REST_S, rise=RISE, window_s=WINDOW_S):
        self.path = Path(log_path).expanduser()
        self.rest_s, self.rise, self.window_s = rest_s, rise, window_s
        self.runs = []
        if self.path.exists():
            for line in self.path.read_text().splitlines():
                if line.strip():
                    self.runs.append(json.loads(line))
        first = next((r for r in self.runs if r.get('median_ma')), None)
        self.baseline = dict(first['median_ma']) if first else None
        self.baseline_source = 'first_run_in_log' if first else None
        self.samples = []      # (t, j2, j3) abs mA, this run
        self.window = []
        self.reason = None

    def check_rest(self, now_wall=None):
        now_wall = time.time() if now_wall is None else now_wall
        if self.runs:
            last = self.runs[-1].get('end_wall')
            if not isinstance(last, (int, float)):
                raise ValueError('stage2 log last run has no end time: check it before another run')
            wait = self.rest_s - (now_wall - last)
            if wait > 0:
                raise ValueError('stage2 rest: wait %.0f s more (>= %.0f s between runs)' % (math.ceil(wait), self.rest_s))

    @staticmethod
    def currents(names, efforts):
        """|mA| for joint2, joint3 from a JointState (name, effort). None if effort is missing or not finite."""
        if not efforts or len(efforts) != len(names):
            return None
        d = dict(zip(names, efforts))
        out = []
        for j in ARM_CURRENT_JOINTS:
            v = d.get(j)
            if not isinstance(v, (int, float)) or not math.isfinite(v):
                return None
            out.append(abs(float(v)))
        return tuple(out)

    def observe(self, t, j2, j3):
        """Returns a stop reason (str) or None."""
        self.samples.append((t, j2, j3))
        self.window.append((t, j2, j3))
        while self.window and t - self.window[0][0] > self.window_s:
            self.window.pop(0)
        if self.window[-1][0] - self.window[0][0] < self.window_s * .9:
            return None
        m = {'joint2': _median([x[1] for x in self.window]), 'joint3': _median([x[2] for x in self.window])}
        if self.baseline is None:
            self.baseline, self.baseline_source = dict(m), 'this_run_first_window'
            return None
        for j in ARM_CURRENT_JOINTS:
            if self.baseline[j] > 0 and m[j] > self.rise * self.baseline[j]:
                self.reason = 'arm current %s %.0f mA > %.0f%% of baseline %.0f mA (C7)' % (
                    j, m[j], self.rise * 100, self.baseline[j])
                return self.reason
        return None

    def finish(self, run_meta, now_wall=None):
        """Append this run (also refused/stopped runs once they touched the robot). Returns the row."""
        row = dict(run_meta, end_wall=time.time() if now_wall is None else now_wall,
                   samples=len(self.samples), baseline_ma=self.baseline, baseline_source=self.baseline_source,
                   median_ma={'joint2': _median([x[1] for x in self.samples]), 'joint3': _median([x[2] for x in self.samples])}
                   if self.samples else None,
                   max_ma={'joint2': max(x[1] for x in self.samples), 'joint3': max(x[2] for x in self.samples)}
                   if self.samples else None,
                   current_stop=self.reason)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.path, 'a') as f:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
        self.runs.append(row)
        return row
