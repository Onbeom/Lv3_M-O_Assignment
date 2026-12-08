"""ARM-SMOOTH R4 pass/fail per case (fake firmware results only; not a real braking/identity certification)."""
import json, os
S = lambda c: json.load(open('out_%s/summary.json' % c))
F = lambda c: [json.loads(x) for x in open('out_%s/fw.jsonl' % c)]
def zero(g): return g is not None and all(abs(v) == 0 for v in g)
res = {}
def add(case, ok, why): res[case] = dict(pass_=bool(ok), why=why)

s = S('t8_cold'); add('T8 cold start', s['activated'] and not [l for l in s['fatal'] if 'P3' in l] and all(c[1] for c in s['commits']),
                     dict(activated=s['activated'], commits=[c[1] for c in s['commits']], t_first_hb=s['t_first_heartbeat']))
for name, case in (('T1 wheels moving at restart (v3r4)', 't1_wheels_restart'), ('T2 old order hazard (v3, must reproduce)', 't2_oldorder_v3')):
    s = S(case); f = F(case); stop = [x for x in f if x.get('event') == 'old_process_stopped'][0]
    hb = [x for x in f if x.get('addr') == 19 and 'event' not in x]; disc = [x for x in f if x.get('event') == 'disconnected']
    mv = s['wheel_moving_s_after_first_packet'][0]; limit = stop['last_hb_age_s'] + .5 + .04
    hb_after_disc = bool(hb and disc and disc[0]['t'] < hb[0]['t'])
    w = dict(moving_s=mv, limit_s=round(limit, 3), imu_wheel_goal=s['imu_wheel_goal'], first_hb_after_disconnect=hb_after_disc, activated=s['activated'])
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
order = [idx('S2 post-IMU firmware reports disconnected'), idx('S2 post-IMU wheels still'), idx('S2 post-IMU heartbeat'), idx('S2 post-IMU arm torque'), idx('S2 post-IMU arm hold')]
add('T9 IMU lapse -> resync', s['activated'] and all(i >= 0 for i in order) and order == sorted(order), dict(order=order, activated=s['activated']))
s = S('t10a_hb_wrap'); add('T10a heartbeat wrap 255->0', s['activated'] and s['heartbeat_values'][:1] == [0], dict(first=s['heartbeat_values'][:3], activated=s['activated']))
f = F('t10b_hb_same_v3'); hb = [x for x in f if x.get('addr') == 19 and 'event' not in x]; con = [x for x in f if x.get('event') == 'connected']
first_connected = bool(hb and con and con[0]['hb'] == hb[0]['data'][0])
add('T10b old v3: first heartbeat = old last value (collision reproduced)', hb and hb[0]['data'][0] == 0 and not first_connected, dict(first_hb=hb[0]['data'][0] if hb else None, first_connect_hb=con[0]['hb'] if con else None))
s = S('t10c_hb_same_v3r4'); add('T10c v3r4 same old value', s['activated'] and s['heartbeat_values'][:1] == [1], dict(first=s['heartbeat_values'][:3], activated=s['activated']))
t7 = [json.loads(x) for x in open('t7_results.jsonl')]; want = dict(live_pid=1, port_held_fuser=1, port_held_proc=1, respawn=1, clean=0, clean_proc=0)
add('T7 P0 pre-launch check', {d['case']: d['rc'] for d in t7} == want, {d['case']: d['rc'] for d in t7})
print(json.dumps(dict(all_pass=all(v['pass_'] for v in res.values()), cases=res), indent=1, ensure_ascii=False))
