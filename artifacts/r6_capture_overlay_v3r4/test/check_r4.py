"""ARM-SMOOTH R4 pass/fail per case (fake firmware results only; not a real braking/identity certification)."""
import json, os
S = lambda c: json.load(open('out_%s/summary.json' % c))
F = lambda c: [json.loads(x) for x in open('out_%s/fw.jsonl' % c)]
def zero(g): return g is not None and all(abs(v) == 0 for v in g)
res = {}
def add(case, ok, why, sd=True):
    if sd:   # Lv3 (12-08): keep shutdown errors visible in the verdict: count, first line, how the split was made
        why = dict(why, shutdown_errors=dict(n=s.get('shutdown_errors_count'), first=(s.get('shutdown_errors') or [None])[0], split=s.get('shutdown_split')))
    res[case] = dict(pass_=bool(ok), why=why)

def t8_ok(s):   # Codex R4-E: full activation + at least one commit, all accepted, no fatal line
    return bool(s['activated'] and s['commit_count'] > 0 and s['commits_all_accepted'] and not s['fatal'])
s = S('t8_cold'); add('T8 cold start', t8_ok(s),
                     dict(activated=s['activated'], commit_count=s['commit_count'], all_accepted=s['commits_all_accepted'], t_first_hb=s['t_first_heartbeat']))
for name, case in (('T1 wheels moving at restart (v3r4)', 't1_wheels_restart'), ('T2 old order hazard (v3, must reproduce)', 't2_oldorder_v3')):
    s = S(case); f = F(case); stop = [x for x in f if x.get('event') == 'old_process_stopped'][0]
    hb = [x for x in f if x.get('addr') == 19 and 'event' not in x]; disc = [x for x in f if x.get('event') == 'disconnected']
    # Codex R4 (12-08): remaining heartbeat time at the first new packet = .5 - age (+ one 40 ms margin); metric is the
    # fake wheel GOAL non-zero time, not a braking time
    mv = s['wheel_goal_nonzero_s_after_first_packet'][0]; limit = .5 - stop['last_hb_age_s'] + .04
    hb_after_disc = bool(hb and disc and disc[0]['t'] < hb[0]['t'])
    w = dict(goal_nonzero_s=mv, limit_s=round(limit, 3), last_hb_age_s=stop['last_hb_age_s'], t_wheels_still_pass=s.get('t_wheels_still_pass'), imu_wheel_goal=s['imu_wheel_goal'], first_hb_after_disconnect=hb_after_disc, activated=s['activated'])
    if case.startswith('t1'):
        add(name, s['activated'] and hb_after_disc and all(zero(g) for g in s['imu_wheel_goal']) and mv <= limit, w)
    else:
        add(name, (not all(zero(g) for g in s['imu_wheel_goal'])) and mv >= 4.0, w)
for name, case in (('T3a stale reply at read 1', 't3a_stale_read1'), ('T3b stale reply at read 3', 't3b_stale_read3'), ('T3c stale reply at model read', 't3c_stale_model')):
    s = S(case); add(name, not s['activated'] and s['heartbeat_writes'] == 0 and not s['writes_before_first_hb'],
                     dict(activated=s['activated'], heartbeats=s['heartbeat_writes'], writes=s['writes_before_first_hb'], fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:2]))
s = S('t4_block_at_start'); add('T4 IMU blocking at start', not s['activated'] and s['heartbeat_writes'] == 0 and not s['writes_before_first_hb'],
                               dict(activated=s['activated'], heartbeats=s['heartbeat_writes'], fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:2]))
s = S('t5_goal_offset'); add('T5 unfinished arm goal 80 ticks', not s['activated'] and not s['commits'] and not s['arm_torque_writes'] and s['heartbeat_writes'] == 0,
                            dict(activated=s['activated'], commits=s['commits'], torque_writes=s['arm_torque_writes'], fatal=[l[l.find('P3'):][:140] for l in s['fatal'] if 'P3' in l][:1]))
s = S('t6_second_open'); so = json.load(open('out_t6_second_open/second_open.json'))
add('T6 second opener', s['activated'] and (so.get('open') == 'EBUSY' or (so['uid'] == 0 and so.get('flock') == 'EWOULDBLOCK')), dict(second=so, first_activated=s['activated']))
s = S('t9_imu_lapse'); L = s['r4_lines']; idx = lambda k: next((i for i, l in enumerate(L) if k in l), -1)
# Lv3 R4 window condition (12-08): S2 order is now disconnected -> still -> arm check -> heartbeat -> hold (as P4 -> P5)
order = [idx('S2 post-IMU firmware reports disconnected'), idx('S2 post-IMU wheels still'), idx('S2 post-IMU arm torque'), idx('S2 post-IMU heartbeat'), idx('S2 post-IMU arm hold')]
add('T9 IMU lapse -> resync', s['activated'] and all(i >= 0 for i in order) and order == sorted(order), dict(order=order, activated=s['activated']))
s = S('t10a_hb_wrap'); add('T10a heartbeat wrap 255->0', s['activated'] and s['heartbeat_values'][:1] == [0], dict(first=s['heartbeat_values'][:3], activated=s['activated']))
s = S('t10b_hb_same_v3'); f = F('t10b_hb_same_v3'); hb = [x for x in f if x.get('addr') == 19 and 'event' not in x]; con = [x for x in f if x.get('event') == 'connected']
first_connected = bool(hb and con and con[0]['hb'] == hb[0]['data'][0])
add('T10b old v3: first heartbeat = old last value (collision reproduced)', hb and hb[0]['data'][0] == 0 and not first_connected, dict(first_hb=hb[0]['data'][0] if hb else None, first_connect_hb=con[0]['hb'] if con else None))
s = S('t10c_hb_same_v3r4'); add('T10c v3r4 same old value', s['activated'] and s['heartbeat_values'][:1] == [1], dict(first=s['heartbeat_values'][:3], activated=s['activated']))
# Codex R4 review (12-08) new cases
def refused_no_write(s):
    return not s['activated'] and s['commit_count'] == 0 and not s['arm_torque_writes']
s = S('t5b_torque_mixed'); add('T5b 199=0 (one servo off) with unfinished goal', refused_no_write(s) and any('199, AND' in l for l in s['fatal']),
                               dict(activated=s['activated'], commits=s['commit_count'], heartbeats=s['heartbeat_writes'], fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:1]))
s = S('t5c_gripper_goal'); add('T5c gripper goal 1000 ticks from present', refused_no_write(s) and any('gripper goal' in l for l in s['fatal']),
                               dict(activated=s['activated'], commits=s['commit_count'], fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:1]))
s = S('t11_preclaim_holder'); add('T11 fd opened before the claim', not s['activated'] and s['heartbeat_writes'] == 0 and any('P1b' in l for l in s['fatal']),
                                  dict(activated=s['activated'], heartbeats=s['heartbeat_writes'], first_packet=s['t_first_packet'], fatal=[l[l.find('P3'):][:160] for l in s['fatal'] if 'P3' in l][:2]))
s = S('t12_fail_after_r4'); add('T12 R4 passes, original activation refused -> NOT activated', s['r4_passed'] and not s['activated'] and not t8_ok(s),
                                dict(r4_passed=s['r4_passed'], activated=s['activated'], fail=s['activation_failure_lines'][:1]))
s = S('t13_millis_wrap'); add('T13 millis wraps 2**32 during P2/P3', t8_ok(s), dict(activated=s['activated'], r4=[l[:90] for l in s['r4_lines'] if 'P2' in l][:1]))
s = S('t14_stale_seq3'); add('T14 three evenly spaced stale millis replies', not s['activated'] and s['heartbeat_writes'] == 0 and not s['writes_before_first_hb'],
                             dict(activated=s['activated'], heartbeats=s['heartbeat_writes'], fatal=[l[l.find('P3'):][:160] for l in s['fatal'] if 'P3' in l][:2], r4=[l[:120] for l in s['r4_lines'] if 'P2' in l][:2]))
# Lv3 R4 window condition (12-08)
s = S('t15_late_confirm'); fw = F('t15_late_confirm')
add('T15 late 15=1 confirmation + host stall: hold not sent past 400 ms from the heartbeat SEND', refused_no_write(s) and any('arm hold not sent' in l for l in s['fatal'])
    and any(e.get('event') == 'host_stall' for e in fw) and not any(e.get('event') == 'commit_joints' for e in fw),
    dict(activated=s['activated'], commits=s['commit_count'], fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:1]))
s = S('t16_220_dropped'); fw = F('t16_220_dropped')
dropped = [e for e in fw if e.get('event') == 'commit_joints' and e.get('reason') == 'modelled_window_lapse']
add('T16 firmware drops the hold 220 -> read-back mismatch refused', not s['activated'] and len(dropped) == 1 and not s['arm_torque_writes']
    and not any(e.get('event') == 'commit_joints' and e.get('accepted') for e in fw) and any('hold = present not verified' in l for l in s['fatal']),
    dict(activated=s['activated'], dropped=len(dropped), fatal=[l[l.find('P3'):][:120] for l in s['fatal'] if 'P3' in l][:1]))
t7 = [json.loads(x) for x in open('t7_results.jsonl')]; want = dict(live_pid=1, port_held_fuser=1, port_held_proc=1, respawn=1, clean=0, clean_proc=0, no_launch_arg=2, missing_launch=1, bad_pid=1, empty_pid=1, fuser_error=1, explicit_no_pid=0)
add('T7 P0 pre-launch check', {d['case']: d['rc'] for d in t7} == want, {d['case']: d['rc'] for d in t7}, sd=False)
print(json.dumps(dict(all_pass=all(v['pass_'] for v in res.values()), cases=res), indent=1, ensure_ascii=False))
