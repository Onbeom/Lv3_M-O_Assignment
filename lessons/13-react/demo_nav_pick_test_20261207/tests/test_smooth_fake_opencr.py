import sys, time, types
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
import smooth_arm_move as S
R = types.SimpleNamespace(GOAL=(200,204,208,212,216), PRESENT=(224,228,232,236,240), CURRENT=(264,266,268,270),
    ACC=(284,288,292,296), VEL=(308,312,316,320), SENTINEL=tuple(0x7FFFFF00+i for i in range(5)), WINDOW_S=.35,
    PROFILE_SENTINEL=0x7FFFFE00)
class Fault(Exception): pass
class CommFault(Fault): pass
R.Fault, R.CommFault = Fault, CommFault
class Bus:
    def __init__(s, p, sag=(0,0,0,0), stall=None, block=None, volt=1240, volt_after=None):
        s.reg = {14:0,16:1,199:1,15:0,19:0}
        s.pos = [float(x) for x in p]; s.goal = list(p); s.mail = list(p); s.t = time.monotonic(); s.vel=8; s.acc_r=3
        s.sag=sag; s.stall=stall; s.block=block; s.commits=[]; s.volt=volt; s.volt_after=volt_after; s.t0=time.monotonic()
    def adv(s):
        now = time.monotonic(); dt = now - s.t; s.t = now
        v = s.vel * S.TICKS_PER_S_PER_VEL
        for j in range(4):
            if s.stall == j: continue
            d = s.goal[j] - s.pos[j]
            if abs(d) <= s.sag[j]: continue                 # P 서보 처짐: 이만큼 모자란 채 멈춤
            d = d - (s.sag[j] if d > 0 else -s.sag[j])
            if s.block and s.block[0] == j: d = max(-abs(d), min(abs(d), s.block[1] - s.pos[j])) if (s.block[1]-s.pos[j])*d > 0 else 0
            s.pos[j] += max(-v*dt, min(v*dt, d))
    def read(s, a, n):
        s.adv()
        if a == 42:
            return s.volt_after[1] if s.volt_after and time.monotonic() - s.t0 > s.volt_after[0] else s.volt
        if a in R.PRESENT: return int(round(s.pos[R.PRESENT.index(a)]))
        if a in R.CURRENT: return 150
        if a in R.GOAL: return s.mailout[R.GOAL.index(a)]
        if a in R.ACC: return s.acc_r
        if a in R.VEL: return s.vel
        if a == 15: return 1 if time.monotonic() - getattr(s, 'hbt', -9) < .5 else 0
        return s.reg.get(a, 0)
    def write(s, a, n, v):
        s.adv()
        if a in R.GOAL: s.mail[R.GOAL.index(a)] = v
        elif a == 220: s.goal[:4] = s.mail[:4]; s.commits.append(list(s.goal[:4]))
        elif a == 222: s.mailout = [int(round(x)) for x in s.goal[:4]] + [2022]
        elif a in R.VEL: s.vtmp = v
        elif a in R.ACC: s.atmp = v
        elif a == 304: s.vel = s.vtmp
        elif a == 328: s.acc_r = s.atmp
        elif a == 19: s.reg[19] = v; s.hbt = time.monotonic()
off = [.7563,.0245,.6243,.0276]
TODAY = [3411,709,3497,2553,2022]
cases = [
 ('today sag j3 18 (real 12-08)', 'front', 'sequential', dict(sag=(4,10,18,8)), 'reached'),
 ('today sag j3 18 overlap', 'front', 'overlap', dict(sag=(4,10,18,8)), 'reached'),
 ('capture from today sag', 'capture', 'sequential', dict(sag=(4,10,18,8)), 'reached'),
 ('battery 11.8 at start', 'front', 'sequential', dict(volt=1180), 'refused'),
 ('battery drops to 11.4 at 2s', 'front', 'sequential', dict(sag=(4,10,18,8), volt_after=(2.0, 1140)), 'hold'),
 ('battery unreadable (0) -> refused', 'front', 'sequential', dict(volt=0), 'refused'),
 ('battery 13.5 out of 3S range -> refused', 'front', 'sequential', dict(volt=1350), 'refused'),
 ('battery garbage mid-run -> continue', 'front', 'sequential', dict(sag=(4,10,18,8), volt_after=(2.0, 0)), 'reached'),
 ('j3 sag 45 > 30 -> stall hold', 'front', 'sequential', dict(sag=(0,0,45,0)), 'hold'),
 ('j2 stuck -> stall hold', 'front', 'sequential', dict(stall=1), 'hold'),
 ('j1 blocked 25 short -> S1 hold', 'front', 'sequential', dict(block=(0, S.to_tick(0, off[0]) + 25)), 'hold'),
]
bad = 0
for name, to, mode, kw, want in cases:
    b = Bus(TODAY, **kw)
    ev=[]; log=lambda k, **k2: ev.append((k, k2))
    tgt = S.TARGETS[to]; t0 = time.monotonic()
    try:
        S.run(S.Arm(b, R, log), R, off, tgt, 12, 4, 900, log, mode); res='reached'; why=''
    except S.Hold as e: res='hold'; why=str(e)
    except S.Refused as e: res='refused'; why=str(e)
    ok = res == want; bad += not ok
    end = [round(x) for x in b.pos[:4]]; T=[S.to_tick(q,o) for q,o in zip(tgt,off)]
    print(('PASS' if ok else 'FAIL'), name, '|', res, why, f'| {time.monotonic()-t0:.1f}s commits {len(b.commits)}',
          '| err', [t-e for t,e in zip(T,end)], '| bias', [k2['joint'] for k,k2 in ev if k=='phase_sag_bias'],
          '| batt', [k2 for k,k2 in ev if k=='battery'][:1])
print('FAILS', bad)
