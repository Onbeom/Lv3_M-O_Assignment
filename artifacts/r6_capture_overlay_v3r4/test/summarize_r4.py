"""ARM-SMOOTH R4 summary for one pty case (fw.jsonl + launch.log): ordering of heartbeat / disconnect / wheels / IMU / arm."""
import json, struct, sys
o = sys.argv[1]; L = [json.loads(x) for x in open(o + '/fw.jsonl')]
t_launch = float(open(o + '/launch_t0').read())
w = [x for x in L if 'addr' in x and 'data' in x and 'event' not in x]   # real WRITE packets only
ev = lambda name: [x for x in L if x.get('event') == name]
first = lambda rows: rows[0]['t'] if rows else None
hb = [x for x in w if x['addr'] == 19]
imu = [x for x in L if x.get('event') == 'loop_blocked' and x.get('why') == 'imu']
goals = ev('wheel_goal'); disc = ev('disconnected')
pk = [x for x in L if 't' in x and ('addr' in x or x.get('event') in ('ping',))]
t_first_pkt = first(pk)
def goal_nonzero_after(t):
    """seconds after t during which the fake WHEEL GOAL was non-zero (not a wheel speed / braking time) (from the start goal and wheel_goal events)."""
    start = [x for x in L if x.get('event') == 'start'][0]
    g_nonzero = bool(goals and goals[0]['reason'] == 'disconnected_motor_step')   # the first change zeroes a start goal
    t_prev, total = t, 0.
    for x in goals:
        if x['t'] < t:
            g_nonzero = any(abs(v) > 0 for v in x['goal']); continue
        if g_nonzero:
            total += x['t'] - t_prev
        t_prev = x['t']; g_nonzero = any(abs(v) > 0 for v in x['goal'])
    return round(total, 3), g_nonzero
lines = [l.rstrip() for l in open(o + '/launch.log')]
import re
# Lv3 (12-08): the ctrl-c marker counts only if it follows the HARNESS SIGINT: run_r4_case.sh records RUN in
# harness_sigint_after_s and timeout sends SIGINT at launch_t0 + RUN; the first signal_handler(signum=2) line after the
# marker must carry a ROS time within [-0.3, +3] s of that instant. Otherwise (no file, no marker, other time) every
# FATAL/ERROR line counts as fatal (fail-closed).
shut, shut_why = len(lines), 'no marker'
_m = next((i for i, l in enumerate(lines) if 'user interrupted with ctrl-c' in l), None)
try:
    _t_sig = t_launch + float(open(o + '/harness_sigint_after_s').read())
except (OSError, ValueError):
    _t_sig = None; shut_why = 'no harness_sigint_after_s'
if _m is not None and _t_sig is not None:
    _h = next((l for l in lines[_m:] if 'signal_handler(signum=2)' in l), None)
    _ht = None
    if _h:
        _mm = re.search(r'\] \[(\d{9,}\.\d+)\]', _h); _ht = float(_mm.group(1)) if _mm else None
    if _ht is not None and -0.3 <= _ht - _t_sig <= 3.0:
        shut, shut_why = _m, 'harness SIGINT +%.3f s' % (_ht - _t_sig)
    else:
        shut_why = 'marker not at harness SIGINT (%s)' % (None if _ht is None else round(_ht - _t_sig, 3))
def ros_t(l):
    m_ = re.search(r'\] \[(\d{9,}\.\d+)\]', l)
    return float(m_.group(1)) if m_ else None
r = dict(
    case=o,
    t_first_packet=round(t_first_pkt - t_launch, 3) if t_first_pkt else None,
    t_first_heartbeat=round(hb[0]['t'] - t_launch, 3) if hb else None,
    heartbeat_values=[x['data'][0] for x in hb][:6], heartbeat_writes=len(hb),
    t_disconnected=[round(x['t'] - t_launch, 3) for x in disc],
    t_imu=[round(x['t'] - t_launch, 3) for x in imu], imu_wheel_goal=[x.get('wheel_goal') for x in imu],
    wheel_goal_events=[(round(x['t'] - t_launch, 3), x['goal'], x['reason']) for x in goals],
    wheel_goal_nonzero_s_after_first_packet=goal_nonzero_after(t_first_pkt) if t_first_pkt else None,
    t_wheels_still_pass=[round(ros_t(l) - t_launch, 3) for l in lines if 'wheels still:' in l and ros_t(l)][:2],
    commits=[(round(x.get('t', 0) - t_launch, 3) if 't' in x else None, x['accepted'], x['goals']) for x in ev('commit_joints')][:4],
    commit_count=len(ev('commit_joints')), commits_all_accepted=all(x['accepted'] for x in ev('commit_joints')),
    servo_moving=ev('servo_moving'),
    arm_torque_writes=[x['data'][0] for x in w if x['addr'] == 199],
    writes_before_first_hb=sorted({x['addr'] for x in w if not hb or x['t'] < hb[0]['t']}),
    stale=ev('stale_reply_injected'), loop_blocked=[(x.get('why'), x.get('s')) for x in ev('loop_blocked')],
    r4_lines=[l[l.find('P3_R4'):][:260] for l in lines if 'P3_R4' in l][:24],
    # 12-08: FATAL/ERROR lines AFTER the run's own end signal ('user interrupted with ctrl-c', sent by timeout -s INT
    # in run_r4_case.sh) are shutdown noise (e.g. robot_state_publisher exit -2) and are reported apart; without that
    # marker every line counts (fail-closed). Activation evidence lines all come before the marker.
    fatal=[l[-260:] for l in lines[:shut] if 'FATAL' in l or 'ERROR]' in l][:6],
    shutdown_errors=[l[-200:] for l in lines[shut:] if 'FATAL' in l or 'ERROR]' in l][:6],
    shutdown_errors_count=sum(1 for l in lines[shut:] if 'FATAL' in l or 'ERROR]' in l), shutdown_split=shut_why,
    # Codex R4-E (12-08): "R4 checks passed" is NOT activation. Activated = the plugin's last on_activate line
    # ("System starting") AND the profile read-back verified AND the spawner reports every controller active AND no
    # hardware activation failure / refusal line anywhere.
    r4_passed=any('P3_R4 recovery checks passed' in l for l in lines),
    profile_verified=any('verified=1' in l and 'P3_CAPTURE_V3 profile' in l for l in lines),
    controllers_active=any('Configured and activated' in l for l in lines),
    activation_failure_lines=[l[-200:] for l in lines if any(k in l for k in ('Failed to activate', 'Refuse activation', 'activation refused', 'initialisation FAILED'))][:4],
    activated=None,
    launch_exit=[l for l in lines if l.startswith('launch_exit')],
    end=dict((k, L[-1].get(k)) for k in ('wheel_goal', 'connected', 'torque_joints', 'torque_wheels')))
r['activated'] = (any('System starting' in l for l in lines) and r['profile_verified'] and r['controllers_active']
                  and not r['activation_failure_lines'])
json.dump(r, open(o + '/summary.json', 'w'), indent=1); print(json.dumps(r, indent=1, ensure_ascii=False))
