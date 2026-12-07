#!/usr/bin/env python3
"""Build the LOCAL v13h capture release folder (v13g withdrawn: L3-17 (3) 6-tick limits): v13e (orbit D1/D2, Lv3 L3-16) + r6_capture_move with incremental sag
compensation (Lv3 stage-1 stop reply) + opencr_current_snapshot.py (v13f, reviewed). PC only: no Pi copy.
On the Pi the v13d state file is COPIED unchanged into the new folder so the lock history carries over (F1).


v13d = v13c recipe with: capture_limits_v2 (LIM_CAPTURE_V2 644ab4ec), B plans (unfold 15c6a3f6 / fold d36ae6d1),
r6_capture_move bound to capture_side_v2 (v1 read3 retracted), stage2_guard (C7), profile schema v5,
pi_capture.launch.py from overlay v2. Original v13 docstring follows.

(v13) Build the LOCAL v13 capture release folder (Lv3 L3-07). PC only: no Pi copy, no manifest, no approval receipt.

v13 = v12 code (unchanged files byte-copied from artifacts/pi_capture_release_v12)
    + current sources of the files changed since v12 (orbit stack, contract, capture_products, capture_session_qc)
    + new: make_capture_profile, camera_mesh_audit, capture_limits, r6_capture_move
    + the two reviewed move plans (unfold 46ce37a8..., fold f2e3c472...)
    + FLAGGED (need explicit Lv3 approval, see FLAGGED): pi_arm_exec.py (current: v4 capture_gate),
      pi_capture.launch.py (overlay pi/, not src), r6.urdf (= artifacts/r6_nominal_v1/robot.urdf).
Excluded on purpose: manifest.json, operation_approval.json (approval turn only), twist_probe.py, test files,
overlay src (separate Pi build path P0~P4), withdrawn plans 8111bd77.../c836a0a3....
Writes SHA256SUMS (per-file) and CHECKS.json (automatic checks below). Refuses if the folder exists.

    python3 lessons/13-react/make_release_v13.py            # build artifacts/pi_capture_release_v13
    python3 lessons/13-react/make_release_v13.py --check DIR  # re-run checks only
"""
import argparse
import ast
import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
V12 = REPO / 'artifacts/pi_capture_release_v12'
import os
DEST = REPO / 'artifacts/pi_capture_release_v13j'  # v13j: power cycled at B, arm back on support (boot3); fold accepts launch hold goal
CHANGED = ['orbit_r6_rig.py', 'orbit_capture_adapter.py', 'orbit_capture_model.py', 'orbit_capture_ros.py',
           'orbit_capture_contract.py', 'capture_products.py', 'capture_session_qc.py']
NEW = ['make_capture_profile.py', 'camera_mesh_audit.py', 'capture_limits.py', 'capture_limits_v2.py', 'r6_capture_move.py', 'stage2_guard.py',
       'opencr_current_snapshot.py']
HELD_GOAL = [2558, 693, 3519, 2510]   # v13d stage-1 report capture_move_20261204T140341.json held_at_present goal
FLAGGED = {'pi_arm_exec.py': HERE / 'pi_arm_exec.py',
           'pi_capture.launch.py': REPO / 'artifacts/r6_capture_overlay_v2/pi/pi_capture.launch.py',
           'r6.urdf': REPO / 'artifacts/r6_nominal_v1/robot.urdf'}
PLAN_DIR = Path(os.environ['P3_PLAN_DIR']).resolve()
PLANS = {n: hashlib.sha256((PLAN_DIR / n).read_bytes()).hexdigest()[:8] for n in ('move_plan_unfold_B.json', 'move_plan_fold_B.json')}
ENV_PREFIX = '644ab4ec'
WITHDRAWN = ('8111bd77', 'c836a0a3', '46ce37a8', 'f2e3c472', '15c6a3f6', 'd36ae6d1', 'ed960c33', '56fd10a6', 'e96e088d')  # + v13c read3 plans (retracted envelope)
V12_SIDECARS = ['reviewed_overlay.json', 'reviewed_sdk_sources.json']
FORBIDDEN_FILES = ('twist_probe.py',)
APPROVED_ACTIONS = ['capture-move', 'snapshot']  # L3-09 (b): snapshot only after a recorded start_mismatch, 1/boot
RECORDS = ('manifest.json', 'operation_approval.json')  # only valid once bound to SHA256SUMS (validated below)
NOT_IN_SUMS = ('SHA256SUMS', 'CHECKS.json') + RECORDS
# r6_capture_move WRITE allowlist as reviewed (L3-01/L3-02): address -> bytes
GOAL = (200, 204, 208, 212, 216); ACC = (284, 288, 292, 296); VEL = (308, 312, 316, 320)
APPROVED_WRITE = {19: 1, 220: 1, 222: 1, 304: 1, 306: 1, 328: 1, 330: 1, **{a: 4 for a in GOAL + ACC + VEL}}
NEVER_WRITE = (149, 199, 221, 305, 329, *range(150, 171))
CMD_VEL_PUBLISHER_ALLOWED = {'pi_exec_cont.py'}  # Pi wheel executor: the only approved /cmd_vel path (PC never)
STDLIB = set(sys.stdlib_module_names)
THIRD = {'numpy', 'PIL', 'rclpy', 'launch', 'launch_ros', 'ament_index_python', 'tf2_ros', 'std_msgs', 'sensor_msgs',
         'nav_msgs', 'geometry_msgs', 'trajectory_msgs', 'builtin_interfaces', 'dynamixel_sdk', 'serial', 'cv2', 'scipy'}
ROS_ONLY = ('rclpy', 'launch', 'launch_ros', 'ament_index_python', 'tf2_ros', 'std_msgs', 'sensor_msgs', 'nav_msgs',
            'geometry_msgs', 'trajectory_msgs', 'dynamixel_sdk')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sources():
    """name -> source path. v12 unchanged files come from the v12 folder itself (byte copy)."""
    out = {}
    for f in sorted(V12.glob('*.py')):
        if f.name in CHANGED or f.name in FLAGGED:
            continue
        out[f.name] = f
    for n in V12_SIDECARS:
        out[n] = V12 / n
    for n in CHANGED + NEW:
        out[n] = HERE / n
    out.update(FLAGGED)
    for n in PLANS:
        out[n] = PLAN_DIR / n
    return out


def imports(path):
    names = set()
    for node in ast.walk(ast.parse(Path(path).read_text())):
        if isinstance(node, ast.Import):
            names |= {a.name.split('.')[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            names.add(node.module.split('.')[0])
    return names


def check(d):
    d = Path(d).resolve(); res = {}; fail = []  # L3-08 R1: absolute path, so __file__ comparisons hold for relative input
    files = sorted(p.name for p in d.iterdir() if p.is_file())
    py = [f for f in files if f.endswith('.py')]
    # 1. forbidden files
    bad = [f for f in files if f in FORBIDDEN_FILES or f.startswith('test_') or f.endswith('_test.py')]
    bad += [p.name + '/' for p in d.iterdir() if not p.is_file() and p.name != 'reports']  # no subfolders (__pycache__); reports/ = runtime output of capture-move
    try:
        listed = {l.split('  ', 1)[1] for l in (d / 'SHA256SUMS').read_text().splitlines()}
    except (OSError, IndexError):
        listed = set()
    unlisted = sorted(set(files) - listed - set(NOT_IN_SUMS)); res['files_not_in_sha256sums'] = unlisted
    if unlisted or not listed:
        fail.append('files not covered by SHA256SUMS: %s' % unlisted)
    res['forbidden_files'] = bad
    if bad:
        fail.append('forbidden files present: %s' % bad)
    # 1b. release records (manifest/approval) are allowed only when bound to SHA256SUMS
    res['release_records'] = validate_records(d, fail)
    # 2. /cmd_vel rule: PC side 0, Pi side pi_exec_cont.py exactly 1 (the only approved wheel executor)
    pubs = {}
    for f in py:
        text = (d / f).read_text()
        n = len(re.findall(r'''create_publisher\([^,]+,\s*['"]/cmd_vel['"]''', text))
        if f == 'pi_exec_cont.py':  # topic is a parameter; default must be /cmd_vel and is the single wheel path
            n += int("'cmd_topic': '/cmd_vel'" in text and "create_publisher(TwistStamped, self.p('cmd_topic')" in text)
        elif '/cmd_vel' in text and 'create_publisher' in text and re.search(r'''['"]/cmd_vel['"]\s*[,)]''', text):
            n += 1
        if n:
            pubs[f] = n
    res['cmd_vel_publishers'] = pubs
    res['cmd_vel_rule'] = 'PC side /cmd_vel publishers 0; Pi side only pi_exec_cont.py, exactly 1'
    if set(pubs) - CMD_VEL_PUBLISHER_ALLOWED or pubs.get('pi_exec_cont.py') != 1:
        fail.append('/cmd_vel rule violated (PC side must be 0, Pi side pi_exec_cont.py exactly 1): %s' % pubs)
    # 3. r6_capture_move write allowlist
    tree = ast.parse((d / 'r6_capture_move.py').read_text()); env = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name) and node.targets[0].id in ('GOAL', 'ACC', 'VEL', 'PRESENT', 'CURRENT', 'WRITE'):
            env[node.targets[0].id] = eval(compile(ast.Expression(node.value), 'r6', 'eval'), {}, dict(env))
    write = env.get('WRITE')
    res['r6_capture_move_write'] = {str(k): v for k, v in sorted((write or {}).items())}
    if write != APPROVED_WRITE or any(a in write for a in NEVER_WRITE):
        fail.append('r6_capture_move WRITE allowlist differs from approved list')
    # 4. capture_limits SHA == plan envelope_sha256 (computed in an isolated interpreter from the bundle copy)
    out = subprocess.run([sys.executable, '-I', '-B', '-c', 'import sys;sys.path.insert(0,sys.argv[1]);import capture_limits as C,capture_limits_v2 as C2;'
                          'assert C.__file__.startswith(sys.argv[1]) and C2.__file__.startswith(sys.argv[1]);print(C.limits_sha(C2.LIM_CAPTURE_V2))', str(d)], capture_output=True, text=True)
    lim = out.stdout.strip(); res['capture_limits_sha256'] = lim
    plans = {}
    for n, prefix in PLANS.items():
        data = json.loads((d / n).read_text()); s = sha(d / n)
        plans[n] = dict(sha256=s, envelope_sha256=data.get('envelope_sha256'))
        if not s.startswith(prefix) or data.get('envelope_sha256') != lim or not lim.startswith(ENV_PREFIX):
            fail.append('plan/envelope mismatch: ' + n)
    unfold = json.loads((d / 'move_plan_unfold_B.json').read_text())
    if unfold.get('fold_plan_sha256') != plans['move_plan_fold_B.json']['sha256']:
        fail.append('unfold plan does not reference the bundled fold plan')
    if any(sha(d / f).startswith(w) for f in files for w in WITHDRAWN):
        fail.append('withdrawn plan present')
    res['plans'] = plans
    # 5. imports resolve inside the bundle only
    local = {p.stem for p in HERE.glob('*.py')} | {Path(f).stem for f in py}
    missing = {}; unknown = {}
    for f in py:
        for m in imports(d / f):
            if m in local and not (d / (m + '.py')).is_file():
                missing.setdefault(f, []).append(m)
            elif m not in local and m not in STDLIB and m not in THIRD:
                unknown.setdefault(f, []).append(m)
    res['unresolved_local_imports'] = missing; res['unknown_imports'] = unknown
    if missing or unknown:
        fail.append('imports not resolvable inside bundle')
    iso = {}
    for f in py:
        if f.endswith('.launch.py'):
            continue
        m = f[:-3]
        code = ('import sys;sys.path.insert(0,sys.argv[1]);import %s as M;import os;'
                'bad=[k for k,v in list(sys.modules.items()) if getattr(v,"__file__",None) and os.path.basename(v.__file__)[:-3] in set(sys.argv[2].split(",")) and not v.__file__.startswith(sys.argv[1])];'
                'print("BAD",bad) if bad else print("OK")' % m)
        r = subprocess.run([sys.executable, '-I', '-B', '-c', code, str(d), ','.join(sorted(local))], capture_output=True, text=True, cwd=str(HERE))
        if r.returncode == 0:
            iso[f] = r.stdout.strip().splitlines()[-1]
        else:
            err = r.stderr.strip().splitlines()[-1] if r.stderr.strip() else 'rc %d' % r.returncode
            mod = re.search(r"No module named '([^'.]+)", err)
            iso[f] = 'ROS_ONLY(%s): AST-checked' % mod.group(1) if mod and mod.group(1) in ROS_ONLY else 'ERROR ' + err
    res['isolated_import'] = iso
    if any(v.startswith('ERROR') or v.startswith('BAD') for v in iso.values()):
        fail.append('isolated import failed or leaked outside bundle')
    res['failures'] = fail
    return res


def validate_records(d, fail):
    present = [n for n in RECORDS if (d / n).exists()]
    if not present:
        return 'absent'
    try:
        sums = dict(reversed(l.split('  ', 1)) for l in (d / 'SHA256SUMS').read_text().splitlines())
        m = json.loads((d / 'manifest.json').read_text())
        listed = {r['name']: r['sha256'] for r in m['files'] + m.get('auxiliary_files', [])}
        if listed != {**sums, 'SHA256SUMS': sha(d / 'SHA256SUMS')}:
            raise ValueError('manifest != SHA256SUMS + SHA256SUMS itself')
        if any(not r['name'].endswith('.py') for r in m['files']):
            raise ValueError('manifest files must be Python (verify_release parses them)')
        for n, s in listed.items():
            if sha(d / n) != s:
                raise ValueError('file changed: ' + n)
        if (d / 'operation_approval.json').exists():
            a = json.loads((d / 'operation_approval.json').read_text())
            if a.get('manifest_sha256') != sha(d / 'manifest.json') or a.get('approved_actions') != APPROVED_ACTIONS or not a.get('review_turn'):
                raise ValueError('approval not bound to manifest / unexpected actions')
        return 'bound'
    except (OSError, ValueError, KeyError, TypeError) as exc:
        fail.append('release records invalid: ' + str(exc)); return 'invalid'


def records(d, review_turn):
    """manifest.json + stage-1 operation_approval.json contents (Lv3 L3-08 (iii)). Returns (manifest_bytes, approval_bytes)."""
    d = Path(d).resolve(); src = sources()
    sums = dict(reversed(l.split('  ', 1)) for l in (d / 'SHA256SUMS').read_text().splitlines())
    v12 = {p.name: sha(p) for p in V12.iterdir() if p.is_file()}
    def row(n):
        return dict(name=n, sha256=sums[n], bytes=(d / n).stat().st_size, source=str(src[n].relative_to(REPO)), v12_sha256=v12.get(n))
    py = sorted(n for n in sums if n.endswith('.py')); aux = sorted(n for n in sums if not n.endswith('.py'))
    manifest = dict(status='operator_setup_candidate', release=d.name, deploy_allowed=False, ssh_executed=False,
                    review='Lv3 REQ-20261204-L3-01~15', files=[row(n) for n in py],
                    auxiliary_files=[row(n) for n in aux] + [dict(name='SHA256SUMS', sha256=sha(d / 'SHA256SUMS'))],
                    sha256sums_sha256=sha(d / 'SHA256SUMS'), base_release='pi_capture_release_v12', base_manifest_sha256=sha(V12 / 'manifest.json'),
                    source_directory=str(HERE), coordinate_frame_profile='r6-logical-v2', capture_profile_schema='r6_orbit_capture_v5',
                    capture_envelope=dict(id='capture_side_v2', sha256='644ab4ec86526b552f3ec33b5058d2db55a14bd3b43a3241718f9d4fddd46816'),
                    auto_home_default=False, orbit_execution_ready=False, mission_execution_ready=False,
                    blockers=['Pi overlay v2 build (p0p4_overlay_build_v3.sh into ~/p3_capture_overlay_v2) not done; pi_capture.launch.py unusable until then',
                              'Verified capture profile (make_capture_profile build) not yet measured',
                              'Stage 2 (measure bringup, profile measure, orbit launch) needs a separate receipt'],
                    omitted=['twist_probe.py', 'test files', 'overlay src (separate Pi build path)', 'withdrawn plans 8111bd77/c836a0a3', 'retracted read3 plans 46ce37a8/f2e3c472'],
                    rollback='New folder only; v12, v13d and Pi home/install are unchanged. Delete the v13h folder to roll back (the v13d state file stays the original).',
                    scope_note='Operator steps are scoped by operation_approval.json; orbit/mission permission is not implied.')
    mb = (json.dumps(manifest, indent=1, ensure_ascii=False) + '\n').encode()
    plans = {k: json.loads((d / n).read_text()) for k, n in (('unfold', 'move_plan_unfold_B.json'), ('fold', 'move_plan_fold_B.json'))}
    approval = dict(manifest_sha256=hashlib.sha256(mb).hexdigest(), review_turn=review_turn, stage=1,
                    approved_actions=list(APPROVED_ACTIONS),
                    capture_move=dict(plan_sha256=dict(unfold=sums['move_plan_unfold_B.json'], fold=sums['move_plan_fold_B.json']),
                                      fold_plan_referenced_by_unfold=plans['unfold'].get('fold_plan_sha256'),
                                      initial_state=dict(state='folded', start_ticks=plans['unfold']['start_ticks'],
                                                         fresh_boot=True),  # v13i unfold reached B; power cycled at B, arm came down (boot3)
                                      operator_watch=True,
                                      budget_per_boot=dict(unfold=1, fold=1), automatic_retry=False, max_current_limit_ma=900,
                                      profile=dict(vel=8, acc=3), power_off_requires='fold status folded_on_support'),
                    snapshot=dict(allowed_only_if='capture-move preflight refused on start-pose mismatch (>23 tick) AND reports/capture_move_state.json records that attempt with start_mismatch=true',
                                  budget_per_boot=1, read_only=True, enforced_by='receipt and procedure (r6_pose_operator is the unchanged v12 file)',
                                  after='re-planned plan has a new SHA and needs re-review and a new receipt'),
                    state_lock=dict(file='reports/capture_move_state.json', enforced_by='r6_capture_move.py',
                                    rules=['attempt recorded atomically before device open; result after',
                                           'unfold only with no history or after fold folded_on_support; fold only after unfold capture_pose_reached',
                                           'stopped/hold/missing result locks every kind across reboots',
                                           'a new receipt epoch starts from capture_move.initial_state, which must agree with the previous epoch (F1)']),
                    decision='User 2026-12-04: skip the load probe; unfold with --operator-watch, user watches and presses Ctrl+C; then orbit',
                    conditions=['Stage 1 recovery only: unfold (from the held stopped pose) then fold; orbit_capture_ros.py needs a separate stage-2 receipt',
                                'reports/capture_move_state.json is the v13d file copied byte-identical (cp -p, SHA compared) BEFORE the first command; never edited',
                                'Preflight requires the held goal == HELD_GOAL exactly (r6_capture_move expect_goal)',
                                'Same boot: unfold <=1, fold <=1; no automatic retry (enforced by r6_capture_move)',
                                'State-file lock is released ONLY by a new reviewed receipt (new SHA); never edit or delete the state file',
                                'If unfold ends in hold (not capture_pose_reached): every later action including fold is forbidden; follow STOP_NOTICE (no power/torque OFF -> snapshot -> re-plan -> re-review)',
                                'Plan SHA fixed: unfold ed960c33..., fold 56fd10a6... (q3_pre80_q4; v1 plans 15c6a3f6/d36ae6d1 withdrawn)',
                                '--current-limit-ma <= 900 only (tool accepts up to 1200; this receipt binds 900)',
                                'Profile 8/3 unchanged',
                                'No bringup or other OpenCR user; exclusive serial port',
                                'Flat ground, arm surroundings (incl. behind) clear, user present',
                                'Power-on per ORBIT_CAPTURE_PLAN section 1 caution (F1: arm torque ON at boot)',
                                'Power off at session end only after fold reports folded_on_support'],
                    limitations=['L3-18 accepted exception, ONLY for unfold-plan samples 2..7 (j3 lifting, j4 still folded) and ONLY for the 3 approved '
                                 'lidar pairs base_scan~link5 / base_scan~gripper_left_link / base_scan~gripper_right_link: model shows new contact '
                                 'with j2 +-6 / j3 +6 (on-path lag); real arm did not touch the lidar at read6. Operator watches the first ~20 s and '
                                 'the start of the j1 rotation and presses Ctrl+C (goal=present hold, no torque write) at any sign of contact.',
                                 'Folded support pairs already < 1.2 mm in the plan may approach 0 mm under sag (model folded approximation); no -1 contact.',
                                 'Gravity model / K=16 mA/tick are estimates; friction or catch is caught only by the response check.'],
                    excluded=['release (149/199 writes)', 'start-inspect', 'snapshot outside the start-mismatch condition', 'measure/capture launch', 'orbit', 'zero', 'limit changes'],
                    stage2_requires=['Pi overlay P0~P4 results', 'stage-1 measured report (current, arrival time, event log)', 'separate receipt'])
    ab = (json.dumps(approval, indent=1, ensure_ascii=False) + '\n').encode()
    return mb, ab


def build(dest=DEST):
    dest = Path(dest).resolve()
    if dest.exists():
        raise SystemExit('v13h folder exists; refusing to overwrite')
    v12_before = {p.name: sha(p) for p in V12.iterdir() if p.is_file()}
    src = sources(); dest.mkdir(parents=True)
    for name, path in sorted(src.items()):
        shutil.copy2(path, dest / name)
    lines = ['%s  %s' % (sha(dest / n), n) for n in sorted(src)]
    (dest / 'SHA256SUMS').write_text('\n'.join(lines) + '\n')
    res = check(dest)
    res['v12_unchanged'] = v12_before == {p.name: sha(p) for p in V12.iterdir() if p.is_file()}
    if not res['v12_unchanged']:
        res['failures'].append('v12 folder changed during build')
    res['flagged_need_approval'] = sorted(FLAGGED)
    res['sources'] = {n: str(p.relative_to(REPO)) for n, p in sorted(src.items())}
    res['sha256sums_sha256'] = sha(dest / 'SHA256SUMS')
    res['not_written'] = ['manifest.json', 'operation_approval.json (capture-move receipt)']
    (dest / 'CHECKS.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    return res


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--check'); p.add_argument('--dest', default=str(DEST))
    p.add_argument('--draft-records', metavar='OUT_DIR', help='write manifest/approval drafts for --check DIR into a NEW folder')
    p.add_argument('--review-turn', default='')
    a = p.parse_args(argv)
    if a.draft_records:
        if not a.check or not a.review_turn:
            p.error('--draft-records needs --check DIR and --review-turn')
        out = Path(a.draft_records)
        if out.exists():
            p.error('draft folder exists')
        res = check(a.check)
        if res['failures']:
            print(json.dumps(res['failures'])); return 2
        mb, ab = records(a.check, a.review_turn); out.mkdir(parents=True)
        (out / 'manifest.json').write_bytes(mb); (out / 'operation_approval.json').write_bytes(ab)
        print(json.dumps(dict(manifest_sha256=sha(out / 'manifest.json'), approval_sha256=sha(out / 'operation_approval.json'), draft=str(out))))
        return 0
    res = check(a.check) if a.check else build(a.dest)
    print(json.dumps(dict(failures=res['failures'], cmd_vel_publishers=res['cmd_vel_publishers'], release_records=res['release_records'],
                          capture_limits_sha256=res['capture_limits_sha256'], isolated_import=res['isolated_import']), ensure_ascii=False, indent=1))
    return 0 if not res['failures'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
