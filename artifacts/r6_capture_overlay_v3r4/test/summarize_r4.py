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
def moving_after(t):
    """seconds after t during which the wheel goal was non-zero (from the start goal and wheel_goal events)."""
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
r = dict(
    case=o,
    t_first_packet=round(t_first_pkt - t_launch, 3) if t_first_pkt else None,
    t_first_heartbeat=round(hb[0]['t'] - t_launch, 3) if hb else None,
    heartbeat_values=[x['data'][0] for x in hb][:6], heartbeat_writes=len(hb),
    t_disconnected=[round(x['t'] - t_launch, 3) for x in disc],
    t_imu=[round(x['t'] - t_launch, 3) for x in imu], imu_wheel_goal=[x.get('wheel_goal') for x in imu],
    wheel_goal_events=[(round(x['t'] - t_launch, 3), x['goal'], x['reason']) for x in goals],
    wheel_moving_s_after_first_packet=moving_after(t_first_pkt) if t_first_pkt else None,
    commits=[(round(x.get('t', 0) - t_launch, 3) if 't' in x else None, x['accepted'], x['goals']) for x in ev('commit_joints')][:4],
    arm_torque_writes=[x['data'][0] for x in w if x['addr'] == 199],
    writes_before_first_hb=sorted({x['addr'] for x in w if not hb or x['t'] < hb[0]['t']}),
    stale=ev('stale_reply_injected'), loop_blocked=[(x.get('why'), x.get('s')) for x in ev('loop_blocked')],
    r4_lines=[l[l.find('P3_R4'):][:260] for l in lines if 'P3_R4' in l][:24],
    fatal=[l[-260:] for l in lines if 'FATAL' in l or 'ERROR]' in l][:6],
    activated=any('System starting' in l for l in lines) or any('P3_R4 recovery checks passed' in l for l in lines),
    launch_exit=[l for l in lines if l.startswith('launch_exit')],
    end=dict((k, L[-1].get(k)) for k in ('wheel_goal', 'connected', 'torque_joints', 'torque_wheels')))
json.dump(r, open(o + '/summary.json', 'w'), indent=1); print(json.dumps(r, indent=1, ensure_ascii=False))
