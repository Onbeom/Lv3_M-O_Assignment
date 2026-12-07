"""Shared R6 arm-task ledger (Codex VLA-SAFETY-CLAUDE-20261205-01 re-review R3-A/B/C, 2026-12-06). Pure logic, no ROS.

One ledger per robot IO. pc_all: the Launcher owns it (its lock IS pub_lock) and binds it to the raw RobotIO, so every
Job / Executor / GuardedIO shares it. Standalone vla_agent: ledger_for(io) attaches one to the io object, so two
Executors on the same io also share it.

pending = an R6 /arm_task id that was published and is neither proven ARRIVED (fresh status, arrived()) nor proven
MEASURED-STOPPED. While pending: no non-stop output (wheels, /pick_task, /arm_task) may leave. A new job, a worker
exit, a timeout, an exception or a cancelled job never clears it. Only clear_arrived(task_id) or observe() with
measured-stop evidence for the CURRENT stop id clears it.

Stop scope (R3-B): send_stop(task_id) publishes only while that task_id is the current pending one. A late stop for a
task that is no longer pending is not sent, so it can never cover a newer arm task (and no newer arm task can be sent
while one is pending). Each send gets a fresh stop id; only the newest stop id's evidence counts.

Evidence (R3-C): pose 'stopped' / busy False only says the Pi published a hold target at the measured pose and its
timer ran out ('held_output'). 'measured_stopped' additionally needs >= 2 fresh statuses for the current stop id,
received after the stop was sent, newer status_seq than at send time, each with joint_age_s and grip_age_s within
MEAS_MAX_AGE_S, finite 4 joints and finite gripper, no fault, busy False, spanning >= SETTLE_WINDOW_S of receipt
time, with every joint within SETTLE_JOINT_TOL_RAD and the gripper within SETTLE_GRIP_TOL of the first sample.
Numbers are nominal (Pi publishes no hold-target/settle field; this is the PC-side proxy), not a measured guarantee.

S1 (Codex re-review 2026-12-06): the settle window must END at the newest counted status and be CURRENT and CONTINUOUS:
now finite; every receipt finite, after the stop, not in the future (now + FUTURE_TOL_S) and non-decreasing in
status_seq order; the newest receipt at most RECEIPT_MAX_AGE_S before now; consecutive receipts at most
SAMPLE_MAX_GAP_S apart; each status carries a NEW measurement (estimated measurement time receipt - age advances by
>= MEAS_ADVANCE_MIN_S for joints and gripper; a republished old measurement does not). Any gap, stale/regressed or
non-ok status breaks the window; only a window that contains the newest valid status can clear. The measurement-time
estimate uses receipt time and the published ages (no Pi measurement stamp/generation field): it is a proxy, and the
proper fix is a Pi status extension (separate request); until then unknown/held_output keeps blocking.
"""
import math
import threading
import uuid

MEAS_MAX_AGE_S = .2          # each counted status: joint and gripper measurement at most this old at publication
SETTLE_WINDOW_S = .3         # receipt span of the stable samples
SETTLE_JOINT_TOL_RAD = .002  # same band the Pi orbit settle uses
SETTLE_GRIP_TOL = .0005
MAX_SAMPLES = 64
RECEIPT_MAX_AGE_S = .3       # S1: newest counted status received at most this long before now
SAMPLE_MAX_GAP_S = .15       # S1: max receipt gap between consecutive statuses of one settle window
FUTURE_TOL_S = .02           # S1: receipt later than now + this -> invalid
MEAS_ADVANCE_MIN_S = .01     # S1: estimated measurement time (receipt - age) must advance at least this per status

_CREATE_LOCK = threading.Lock()


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _vec(v, n):
    if not isinstance(v, (list, tuple)) or len(v) != n or not all(_finite(x) for x in v):
        return None
    return [float(x) for x in v]


def _sample_ok(d):
    """One status that may count toward a measured stop (identity checks are done by the caller)."""
    ja, ga = d.get('joint_age_s'), d.get('grip_age_s')
    return (d.get('busy') is False and d.get('pose') == 'stopped' and not d.get('fault')
            and _finite(ja) and 0 <= ja <= MEAS_MAX_AGE_S and _finite(ga) and 0 <= ga <= MEAS_MAX_AGE_S
            and _vec(d.get('joints'), 4) is not None and _finite(d.get('gripper')))


def stop_evidence(samples, stop_id, seq0, sent_t, now=None):
    """samples: [(status_dict, receipt_t)] in arrival order. now: current monotonic time (required for
    'measured_stopped'). Returns one of
    'none'             no status for this stop id after it was sent
    'rejected'         the Pi reported a fault for this stop id (hold unavailable) -> keep pending
    'held_output'      hold published (pose stopped, no fault) but a current continuous settle not proven
    'measured_stopped' see module doc (incl. S1)."""
    mine = []
    for d, t in samples:
        if not isinstance(d, dict) or d.get('arm_task_id') != stop_id or not _finite(t) or not _finite(sent_t) or t <= sent_t:
            continue
        if type(d.get('status_seq')) is not int or (type(seq0) is int and d['status_seq'] <= seq0):
            continue
        mine.append((d, t))
    if not mine:
        return 'none'
    if any(d.get('fault') for d, _ in mine):
        return 'rejected'
    mine.sort(key=lambda x: x[0]['status_seq'])
    held = 'held_output' if any(d.get('pose') == 'stopped' and not d.get('fault') for d, _ in mine) else 'none'
    if not _finite(now):
        return held
    dn, tn = mine[-1]
    if not _sample_ok(dn) or tn > now + FUTURE_TOL_S or now - tn > RECEIPT_MAX_AGE_S:
        return held
    qn, gn = _vec(dn['joints'], 4), float(dn['gripper'])
    mj, mg = tn - dn['joint_age_s'], tn - dn['grip_age_s']
    for d, t in reversed(mine[:-1]):
        if not _sample_ok(d) or t > tn or tn - t > SAMPLE_MAX_GAP_S:
            break
        q = _vec(d['joints'], 4)
        if max(abs(a - b) for a, b in zip(q, qn)) > SETTLE_JOINT_TOL_RAD or abs(float(d['gripper']) - gn) > SETTLE_GRIP_TOL:
            break
        if mj - (t - d['joint_age_s']) < MEAS_ADVANCE_MIN_S or mg - (t - d['grip_age_s']) < MEAS_ADVANCE_MIN_S:
            break
        tn, mj, mg = t, t - d['joint_age_s'], t - d['grip_age_s']
        if mine[-1][1] - t >= SETTLE_WINDOW_S:
            return 'measured_stopped'
    return held


class ArmLedger:
    def __init__(self, lock=None):
        self.lock = lock if lock is not None else threading.RLock()
        self.pending = None          # dict(task_id, stop_id, stop_seq0, stop_sent_t, samples, last_seq, evidence)
        self.history = []            # (event, task_id, detail) for logs / tests

    # ---- queries ----
    @property
    def pending_id(self):
        with self.lock:
            return None if self.pending is None else self.pending['task_id']

    def blocked(self):
        """True while a non-stop output must not leave. Call with or without the lock held."""
        with self.lock:
            return self.pending is not None

    # ---- state changes (all under self.lock) ----
    def mark_pending(self, task_id, reason='marked'):
        """Record an arm task as in flight without sending (used when a send may have happened, or by tests)."""
        if not isinstance(task_id, str) or not task_id:
            raise ValueError('arm task id required')
        with self.lock:
            if self.pending is not None and self.pending['task_id'] != task_id:
                raise ValueError('another arm task is pending: ' + self.pending['task_id'])
            if self.pending is None:
                self.pending = dict(task_id=task_id, stop_id=None, stop_seq0=None, stop_sent_t=None, samples=[],
                                    last_seq=None, evidence='none')
                self.history.append(('pending', task_id, reason))

    def send_task(self, io, task):
        """Atomically: refuse if anything is pending, else mark pending THEN publish (a raising publish keeps it
        pending: whether it left is unknown). Returns True if published."""
        tid = task.get('arm_task_id')
        with self.lock:
            if self.pending is not None:
                self.history.append(('task_refused', tid, self.pending['task_id']))
                return False
            self.mark_pending(tid, 'sent')
            io.send_json(io.arm_task, task)
            return True

    def send_stop(self, io, task_id, status_seq, now):
        """Publish a scoped stop for task_id only while it is the current pending task. Returns the stop id or None.
        status_seq: newest arm status_seq seen before sending (evidence must be newer). Publish errors propagate and
        leave the previous stop id (if any) in place; the task stays pending."""
        with self.lock:
            if self.pending is None or self.pending['task_id'] != task_id:
                self.history.append(('stop_out_of_scope', task_id, None if self.pending is None else self.pending['task_id']))
                return None
            sid = 'arm-stop:' + uuid.uuid4().hex
            io.send_json(io.arm_task, {'action': 'stop', 'arm_task_id': sid, 'target_arm_task_id': task_id})
            p = self.pending
            p.update(stop_id=sid, stop_seq0=status_seq if type(status_seq) is int else None, stop_sent_t=now,
                     samples=[], evidence='none')
            self.history.append(('stop_sent', task_id, sid))
            return sid

    def observe(self, snap, now=None):
        """Feed the newest /arm_status snapshot (status_dict, receipt_t) at time now. Clears pending only on a current,
        continuous measured-stop window for the current stop id (S1: without a finite now nothing clears).
        Returns the evidence string ('none' when nothing is pending)."""
        with self.lock:
            p = self.pending
            if p is None:
                return 'none'
            if p['stop_id'] is None:
                return 'none'
            if isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict):
                d, t = snap
                seq = d.get('status_seq')
                if type(seq) is int and (p['last_seq'] is None or seq > p['last_seq']) and d.get('arm_task_id') == p['stop_id']:
                    p['last_seq'] = seq
                    p['samples'].append((dict(d), t))
                    del p['samples'][:-MAX_SAMPLES]
            ev = stop_evidence(p['samples'], p['stop_id'], p['stop_seq0'], p['stop_sent_t'], now)
            p['evidence'] = ev
            if ev == 'measured_stopped':
                self.history.append(('measured_stopped', p['task_id'], p['stop_id']))
                self.pending = None
            return ev

    def clear_arrived(self, task_id):
        """Arrival was proven by a fresh validated status (pick_r6_guard.validate_arm + arrived())."""
        with self.lock:
            if self.pending is not None and self.pending['task_id'] == task_id and self.pending['stop_id'] is None:
                self.history.append(('arrived', task_id, None))
                self.pending = None
                return True
            return False


def ledger_for(io):
    """The ledger shared by everything that drives this io (GuardedIO exposes its Launcher's ledger)."""
    led = getattr(io, 'arm_ledger', None)
    if isinstance(led, ArmLedger):
        return led
    with _CREATE_LOCK:
        led = getattr(io, 'arm_ledger', None)
        if not isinstance(led, ArmLedger):
            led = ArmLedger()
            io.arm_ledger = led
        return led


def bind(io, ledger):
    """Attach the Launcher ledger to the raw io. A different ledger already bound -> refuse (fail closed)."""
    with _CREATE_LOCK:
        cur = getattr(io, 'arm_ledger', None)
        if cur is None:
            io.arm_ledger = ledger
        elif cur is not ledger:
            raise ValueError('io already bound to another arm ledger')
