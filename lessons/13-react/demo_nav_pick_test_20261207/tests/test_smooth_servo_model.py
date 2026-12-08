"""12-08 실물 2회째(j3 1323 mA hold) 재현용 서보 모형 가짜 OpenCR.
서보 내부 목표(ref)는 커밋된 goal을 향해 프로파일 속도로 가고, 관절은 ref를 따라가되 구역별 최대 속도로 제한(깊은 접힘 j3 마찰),
전류 = 8.8 mA/tick × |ref − 관절| + 기본(중력). 처짐은 |ref−관절| ≤ sag면 멈춤.
8.8 mA/tick은 실물 2회째(1.1 s, 47 tick 이동, 1323 mA)에서 맞춘 값(ref 약 190 tick 앞섬 → 오차 ~150 tick)."""
import sys, time, types
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
import smooth_arm_move as S
R = types.SimpleNamespace(GOAL=(200,204,208,212,216), PRESENT=(224,228,232,236,240), CURRENT=(264,266,268,270),
    ACC=(284,288,292,296), VEL=(308,312,316,320), SENTINEL=tuple(0x7FFFFF00+i for i in range(5)), WINDOW_S=.35,
    PROFILE_SENTINEL=0x7FFFFE00)
class Fault(Exception): pass
class CommFault(Fault): pass
R.Fault, R.CommFault = Fault, CommFault
K_MA, BASE = 8.8, (0, 100, 250, 50)
class Bus:
    def __init__(s, p, zone=None, stick=None, sag=(4,10,18,8), volt=1206, base=BASE, k=K_MA):
        s.reg = {14:0,16:1,199:1,15:0,19:0}
        s.pos = [float(x) for x in p]; s.ref = [float(x) for x in p]; s.goal = list(p); s.mail = list(p)
        s.t = s.t0 = time.monotonic(); s.vel=8; s.acc_r=3; s.zone=zone; s.stick=stick; s.sag=sag; s.volt=volt; s.commits=0; s.base=base; s.k=k
    def adv(s):
        now = time.monotonic(); dt = now - s.t; s.t = now
        v = s.vel * S.TICKS_PER_S_PER_VEL
        for j in range(4):
            d = s.goal[j] - s.ref[j]; s.ref[j] += max(-v*dt, min(v*dt, d))
            e = s.ref[j] - s.pos[j]
            if abs(e) <= s.sag[j]: continue
            e -= s.sag[j] if e > 0 else -s.sag[j]
            vmax = v * 1.2
            if s.zone and s.zone[0] == j and s.pos[j] > s.zone[1]: vmax = s.zone[2]
            if s.stick and s.stick[0] == j and now - s.t0 < s.stick[1]: vmax = 0
            s.pos[j] += max(-vmax*dt, min(vmax*dt, e))
    def cur(s, j):
        e = abs(s.ref[j] - s.pos[j])
        return int((s.base[j] + s.k * max(0, e - s.sag[j])) / S.MA_PER_UNIT) * (-1 if s.ref[j] < s.pos[j] else 1)
    def read(s, a, n):
        s.adv()
        if a == 42: return s.volt
        if a in R.PRESENT: return int(round(s.pos[R.PRESENT.index(a)]))
        if a in R.CURRENT: return s.cur(R.CURRENT.index(a))
        if a in R.GOAL: return s.mailout[R.GOAL.index(a)]
        if a in R.ACC: return s.acc_r
        if a in R.VEL: return s.vel
        if a == 15: return 1 if time.monotonic() - getattr(s, 'hbt', -9) < .5 else 0
        return s.reg.get(a, 0)
    def write(s, a, n, v):
        s.adv()
        if a in R.GOAL: s.mail[R.GOAL.index(a)] = v
        elif a == 220: s.goal[:4] = s.mail[:4]; s.commits += 1
        elif a == 222: s.mailout = [int(round(x)) for x in s.goal[:4]] + [2022]
        elif a in R.VEL: s.vtmp = v
        elif a in R.ACC: s.atmp = v
        elif a == 304: s.vel = s.vtmp
        elif a == 328: s.acc_r = s.atmp
        elif a == 19: s.reg[19] = v; s.hbt = time.monotonic()
off = [.7563,.0245,.6243,.0276]
RUN2 = [3417,708,3533,2510,2022]
ZONE = (2, 3470, 43.0)                      # j3 > 3470: 실물 2회째 47 tick/1.1 s
cases = [
 ('run2 replay, old one-shot goal (lead 5000)', dict(zone=ZONE), dict(lead=5000), 'hold', 'current'),
 ('run2 start, lead 60 (new default)', dict(zone=ZONE), dict(), 'reached', ''),
 ('run2 start, lead 60, overlap', dict(zone=ZONE), dict(mode='overlap'), 'reached', ''),
 ('j3 stuck 2.5 s then moves (v13m-like stiction)', dict(zone=ZONE, stick=(2, 2.5)), dict(), 'reached', ''),
 ('j3 stuck forever -> stall hold', dict(zone=ZONE, stick=(2, 999)), dict(), 'hold', 'stalled'),
 ('slower zone 20 tick/s', dict(zone=(2, 3470, 20.0)), dict(), 'reached', ''),
 ('j3 creeps 6 tick/s at 750 mA, final goal already sent -> cumulative 8 s hold (Lv3 C2)',
  dict(zone=(2, 3300, 6.0), base=(0, 100, 750, 50), k=0.0), dict(start=[3417, 708, 3415, 2510, 2022]), 'hold', 'cumulative'),
]
bad = 0
for name, bk, rk, want, why_has in cases:
    b = Bus(rk.pop('start', RUN2), **bk); ev=[]; log=lambda k, **k2: ev.append((k, k2))
    mode = rk.pop('mode', 'sequential'); t0 = time.monotonic()
    try:
        S.run(S.Arm(b, R, log), R, off, S.TARGETS['front'], 12, 4, 900, log, mode, **rk); res='reached'; why=''
    except S.Hold as e: res='hold'; why=str(e)
    except S.Refused as e: res='refused'; why=str(e)
    ok = res == want and why_has in why; bad += not ok
    pk = next((k2.get('peak_current_ma') for k, k2 in ev if k in ('done', 'held_at_present')), None)
    T = [S.to_tick(q, o) for q, o in zip(S.TARGETS['front'], off)]
    print(('PASS' if ok else 'FAIL'), name, '|', res, why[:90], f'| {time.monotonic()-t0:.1f}s commits {b.commits}',
          '| peak mA', pk, '| throttled', sum(k == 'lead_throttled' for k, _ in ev),
          '| bias', [k2['joint'] for k, k2 in ev if k == 'phase_sag_bias'], '| err', [t - round(x) for t, x in zip(T, b.pos)])

# Lv3 C2: 디스크 여유 검사·fsync 쓰기
import shutil, tempfile, os, collections
DU = collections.namedtuple('DU', 'total used free')
orig = shutil.disk_usage
shutil.disk_usage = lambda p: DU(15 << 30, 14 << 30, 453 << 20)
try:
    S.main(['--to', 'front']); r = 'no exit'
except SystemExit as e:
    r = str(e)
shutil.disk_usage = orig
ok = '디스크 여유 453 MB < 500' in r; bad += not ok
print(('PASS' if ok else 'FAIL'), 'disk 453 MB -> refused before any write |', r)
d = tempfile.mkdtemp(); f = os.path.join(d, 'x.json'); S.write_synced(f, '{"a": 1}')
ok = open(f).read() == '{"a": 1}'; bad += not ok
print(('PASS' if ok else 'FAIL'), 'write_synced writes and fsyncs')
print('FAILS', bad)
