#!/usr/bin/env python3
"""Separate orbit alignment experiment. The installed recorder and launch stay unchanged.

simulate: pure wheel-deadband model, no ROS.
capture --dry: original read-only preflight, no actuator packets.
capture: requires a NEW, hash-bound Lv3 review receipt; none is shipped.
This is data collection, never a text/LLM/Nav2/grasp demonstration.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

MIN_WZ = .12
MAX_WZ = .15
TOL = math.radians(3)
DEADLINE_S = 20.
PROGRESS_WINDOW_S = 3.
PROGRESS_RAD = math.radians(.5)
EXPECTED_RECORDER_SHA = '743caa588251'
EXPECTED_CTL_SHA = '61b4cc6afce3'


def orbit_frame(meta):
    """Alignment frames are not orbit training data and need not consume PNG IO."""
    return isinstance(meta, dict) and meta.get('phase') == 'orbit'


def saver_variant(base):
    class OrbitOnlyLowPrioritySaver(base):
        def __init__(self, root):
            self.alignment_skipped = 0
            self.writer_nice = None
            self.priority_error = None
            super().__init__(root)

        def run(self):
            # Linux per-thread niceness: only this newly created PNG worker, never the launch/driver.
            try:
                own_tid = threading.get_native_id()
                os.setpriority(os.PRIO_PROCESS, own_tid, 10)
                self.writer_nice = os.getpriority(os.PRIO_PROCESS, own_tid)
            except OSError as exc:
                self.priority_error = repr(exc)
            super().run()

        def put(self, idx, rgb, depth, meta):
            if not orbit_frame(meta):
                self.alignment_skipped += 1
                return
            super().put(idx, rgb, depth, meta)

        def close(self):
            super().close()
            (self.root / 'test_writer.json').write_text(json.dumps(dict(
                test_variant='orbit_alignment_test_20261207',
                purpose='real_data_collection_not_performance_demo',
                alignment_frames_skipped=self.alignment_skipped,
                png_worker_nice=self.writer_nice, priority_error=self.priority_error,
                original_sensor_stale_bounds_preserved=True,
                physical_latency_improvement_verified=False), indent=2) + '\n')
    return OrbitOnlyLowPrioritySaver


class AlignExperiment:
    """Same 3-degree tolerance; bounded turn speed plus deadline/progress watchdog.

    A software experiment, not an established physical minimum wheel speed.
    Feedback is the original odom-based target bearing, not elapsed time integration.
    """
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.started = self.mark_time = None
        self.mark_error = None

    def __call__(self, phi, phi0):
        if not all(math.isfinite(x) for x in (phi, phi0)):
            raise RuntimeError('alignment_nonfinite_feedback')
        error = math.atan2(math.sin(phi - phi0), math.cos(phi - phi0))
        magnitude = abs(error)
        now = self.clock()
        if self.started is None:
            self.started = self.mark_time = now
            self.mark_error = magnitude
        if now - self.started > DEADLINE_S:
            raise RuntimeError('alignment_deadline_20s')
        if magnitude <= TOL:
            return 0., True
        if self.mark_error - magnitude >= PROGRESS_RAD:
            self.mark_error, self.mark_time = magnitude, now
        elif now - self.mark_time >= PROGRESS_WINDOW_S:
            raise RuntimeError('alignment_no_progress_3s')
        return math.copysign(min(MAX_WZ, max(MIN_WZ, .8 * magnitude)), error), False


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def checked_recorder(directory):
    directory = Path(directory).resolve()
    recorder, control = directory / 'orbit_simple.py', directory / 'orbit_simple_ctl.py'
    if not sha(recorder).startswith(EXPECTED_RECORDER_SHA) or not sha(control).startswith(EXPECTED_CTL_SHA):
        raise ValueError('Recorder/control differ from the inspected version. Review the new pair first.')
    return recorder, control


def review_gate(path, recorder, control):
    if path is None:
        raise ValueError('No new Lv3 receipt: actual capture with this TEST variant is blocked.')
    data = json.loads(Path(path).read_text())
    expected = {'recorder': sha(recorder), 'control': sha(control), 'test': sha(__file__)}
    if (data.get('scope') != 'orbit_alignment_test_20261207' or data.get('approved') is not True
            or not isinstance(data.get('review_turn'), str) or not data['review_turn'].strip()
            or data.get('sha256') != expected):
        raise ValueError('Missing, unapproved, or mismatched NEW Lv3 test receipt.')


def validate_capture_args(args):
    # Do not allow this experiment to weaken the reviewed obstacle/freshness/arm bounds.
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--no-ring-check', action='store_true')
    ap.add_argument('--v', type=float, default=.04)
    ap.add_argument('--arm-tol', type=float, default=.05)
    ap.add_argument('--r-min', type=float, default=.35)
    ap.add_argument('--r-max', type=float, default=.90)
    ap.add_argument('--r-tol', type=float, default=.10)
    ap.add_argument('--front-stop', type=float, default=.32)
    ap.add_argument('--ring-pad', type=float, default=.05)
    ap.add_argument('--margin-px', type=float, default=40)
    ap.add_argument('--laps', type=float, default=1.)
    ap.add_argument('--hz', type=float, default=5.)
    a, _ = ap.parse_known_args(args)
    vals = (a.v, a.arm_tol, a.r_min, a.r_max, a.r_tol, a.front_stop, a.ring_pad, a.margin_px, a.laps, a.hz)
    if (not all(math.isfinite(v) for v in vals) or a.no_ring_check or not 0 < a.v <= .04
            or not 0 < a.arm_tol <= .05 or a.r_min < .35 or not a.r_min <= a.r_max <= .9
            or not 0 < a.r_tol <= .10 or a.front_stop < .32 or a.ring_pad < .05
            or a.margin_px < 40 or not 0 < a.laps <= 1. or not 0 < a.hz <= 5.):
        raise ValueError('Test bounds cannot relax ring check, speed, arm tolerance, or radius error.')


def simulate(controller, deadband=.075, yaw_scale=1., duration=25., initial_deg=9.1):
    """Illustrative static-friction model only. deadband is NOT a measured robot value."""
    class Clock:
        t = 0.
        def __call__(self):
            return self.t
    clock = Clock()
    ctl = AlignExperiment(clock) if controller == 'test' else None
    phi0, phi = math.pi / 2, math.pi / 2 + math.radians(initial_deg)
    trace, reason = [], 'model_timeout'
    while clock.t < duration:
        try:
            if ctl is not None:
                w, done = ctl(phi, phi0)
            else:
                e = math.atan2(math.sin(phi - phi0), math.cos(phi - phi0))
                done = abs(e) <= TOL
                w = 0. if done else math.copysign(min(.15, max(.05, .8 * abs(e))), e)
        except RuntimeError as exc:
            reason = str(exc)
            break
        actual = w * yaw_scale if abs(w) >= deadband else 0.
        trace.append(dict(t=round(clock.t, 2), error_deg=math.degrees(phi - phi0),
                          commanded_wz=w, modeled_actual_wz=actual))
        if done:
            reason = 'aligned'
            break
        phi -= actual * .1
        clock.t += .1
    return dict(controller=controller, simulation_only=True, physical_verified=False,
                assumed_deadband_rad_s=deadband, reason=reason, trace=trace)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='mode', required=True)
    sm = sub.add_parser('simulate')
    sm.add_argument('--out', type=Path, required=True)
    cap = sub.add_parser('capture', add_help=False)
    cap.add_argument('--recorder-dir', type=Path, default=Path(__file__).resolve().parents[1])
    cap.add_argument('--review-receipt', type=Path)
    a, remaining = ap.parse_known_args()
    if a.mode == 'simulate':
        if remaining:
            ap.error('Unknown simulation argument')
        results = [simulate(c, deadband=d) for d in (0., .075, .20) for c in ('original', 'test')]
        a.out.write_text(json.dumps(results, indent=2) + '\n')
        for r in results:
            print(r['controller'], 'assumed deadband', r['assumed_deadband_rad_s'], r['reason'])
        return 0
    validate_capture_args(remaining)
    recorder, control = checked_recorder(a.recorder_dir)
    if '--dry' not in remaining:
        review_gate(a.review_receipt, recorder, control)
    sys.path.insert(0, str(recorder.parent))
    spec = importlib.util.spec_from_file_location('orbit_data_collection_test_source', recorder)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.align_cmd = AlignExperiment()
    module.Saver = saver_variant(module.Saver)
    sys.argv = [str(recorder)] + remaining
    print('TEST: .12–.15 rad/s alignment; 20s/3s watchdog; orbit-only PNG, own PNG worker nice=10.', flush=True)
    try:
        return module.main()
    finally:
        if 'rclpy' in sys.modules:
            sys.modules['rclpy'].try_shutdown()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError) as exc:
        print('BLOCKED:', exc, file=sys.stderr)
        sys.exit(2)
