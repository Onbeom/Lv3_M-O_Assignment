#!/usr/bin/env python3
"""Manifest/SHA256SUMS/CHECKS for the LOCAL v13o folder (Lv3 ARM-SMOOTH re-decision after Codex A-R2/A-R3).
v13o = v13n byte copy except r6_capture_move.py (continuous chain, cap 60 on the final goal, end cut, fast-arrival hold)
and unfold_v13o.sh (replaces unfold_v13n.sh). No receipt is written (draft only). PC only: no Pi copy.
    python3 lessons/13-react/make_release_v13o.py"""
import hashlib, json
from pathlib import Path
REPO = Path(__file__).resolve().parents[2]
N, O = REPO / 'artifacts/pi_capture_release_v13n', REPO / 'artifacts/pi_capture_release_v13o'
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
m = json.loads((N / 'manifest.json').read_text())
for row in m['files']:
    p = O / row['name']; assert p.is_file(), row['name']
    if row['name'] == 'r6_capture_move.py':
        row.update(sha256=sha(p), bytes=p.stat().st_size, source='artifacts/pi_capture_release_v13o/r6_capture_move.py (v13n + Codex A-R2/A-R3)')
    else:
        assert sha(p) == row['sha256'], ('unchanged file differs', row['name'])
aux = [r for r in m['auxiliary_files'] if r['name'] not in ('unfold_v13n.sh', 'SHA256SUMS')]
for r in aux:
    assert sha(O / r['name']) == r['sha256'], r['name']
w = O / 'unfold_v13o.sh'
aux.append(dict(name='unfold_v13o.sh', sha256=sha(w), bytes=w.stat().st_size, source='new (v13o)'))
names = sorted([r['name'] for r in m['files']] + [r['name'] for r in aux])
(O / 'SHA256SUMS').write_text(''.join(f'{sha(O / n)}  {n}\n' for n in names))
aux.append(dict(name='SHA256SUMS', sha256=sha(O / 'SHA256SUMS')))
m.update(release='pi_capture_release_v13o', auxiliary_files=aux, sha256sums_sha256=sha(O / 'SHA256SUMS'),
         review='Lv3 ARM-SMOOTH re-decision 2026-12-07 (A-R2 (a), A-R3) after Codex 10:36; Codex 13:18 R1/R3 fixed per Lv3 0-EM (R1-a/b/c); Codex re-review pending',
         base_release_direct='pi_capture_release_v13n', base_release_direct_manifest_sha256=sha(N / 'manifest.json'),
         rollback='New folder only; v13m/v13n and their state/reports are unchanged. Delete ~/p3_capture_release_v13o to roll back.',
         change_note=('Codex A-R2/A-R3 (Lv3 re-decision): rolling lead 60..240 and the A-R1 drive-mode probe removed. --continuous = '
                      'continuous chain: next goal = present + 60 (cap first) cut at the run end, re-commit when <= 40 remain; every '
                      'continuous commit checks the FINAL vector |goal-present| <= 60 on all joints before the 220 trigger; fast-arrival '
                      'hold (aux, not a Drive Mode certificate); moving-joint bias reset per run; receipt needs continuous_chain + '
                      'goal_lead_max_ticks (old rolling fields refused). CommFault reports keep last_verified_goal and unverified_goal apart. '
                      'Default CLI (8/3, step) behaves as v13m/v13n (move() byte-identical). '
                      'Codex 13:18 R1 (Lv3 0-EM R1-a/b/c): all four joints read in the heartbeat window, margin = ceil(v_sag x (age + trigger '
                      'estimate)) + noise with v_sag 20 tick/s (real stationary drift max 4.4 tick/s, artifacts/vsag_logs_20261207); '
                      'target+margin > 60 -> hold without 220; after 220 the needed margin is recomputed with the real trigger time -> hold if '
                      'exceeded; non-moving joints over v_sag over .25 s -> hold. Claim: sample-based <= 60 - margin; exposure at application '
                      '<= 60 estimated under the v_sag monitor. R3: stop reports say "hold" only with a verified hold (no pending goal).'))
(O / 'manifest.json').write_text(json.dumps(m, indent=1))
(O / 'CHECKS.json').write_text(json.dumps(dict(
    kind='v13n derivative (Codex A-R2/A-R3)', tests='test_r6_capture_move_v13o 29 passed (incl. Codex cap_race, v_sag, stop-report wording) + test_r6_capture_move 29 passed on the v13o module',
    torque_writes_added=False, new_writes=[], new_reads=['present of all four joints inside the heartbeat window before 220', 'present of the changed joint after 220', 'stationary-joint present for the v_sag monitor (existing watch reads)'],
    current_limit_ma=900, free_retry=True, receipt='draft only (operation_approval.draft.json)'), indent=1))
print('manifest', sha(O / 'manifest.json')[:8], 'SHA256SUMS', sha(O / 'SHA256SUMS')[:8], 'r6_capture_move', sha(O / 'r6_capture_move.py')[:8],
      'draft', sha(O / 'operation_approval.draft.json')[:8])
