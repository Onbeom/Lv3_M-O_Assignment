"""12-08 grip_inside: 그리퍼가 .019 끝(1222 tick=.01901)이면 .018(1266)로 커밋, 안쪽이면 쓰지 않음, 커밋 안 먹으면 Fault."""
import sys, time
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/tests')
import importlib.util
spec = importlib.util.spec_from_file_location('F', __file__.replace('test_grip_inside.py', 'test_smooth_fake_opencr.py'))
src = open(spec.origin).read().split('off = [.7563')[0]          # 가짜 Bus·R만 가져옴(사례 실행 제외)
F = {}; exec(src, F)
S, R, Bus = F['S'], F['R'], F['Bus']


class GBus(Bus):
    def __init__(s, p, grip_moves=True, **kw):
        super().__init__(p, **kw); s.g_goal = p[4]; s.grip_moves = grip_moves; s.writes = []
    def read(s, a, n):
        if a == 240:
            return int(s.g_goal if s.grip_moves else s.pos[4])
        return super().read(a, n)
    def write(s, a, n, v):
        s.writes.append(a)
        if a == 221:
            if s.grip_moves: s.g_goal = s.mail[4]
            return
        if a == 222:
            super().write(a, n, v); s.mail[4] = int(s.g_goal); return
        super().write(a, n, v)


bad = 0
def case(name, start_grip, want, moves=True):
    global bad
    b = GBus([3411, 709, 3497, 2553, start_grip], grip_moves=moves); ev = []
    log = lambda k, **k2: ev.append((k, k2))
    arm = S.Arm(b, R, log)
    g = arm.read_goals()
    try:
        g2 = S.grip_inside(arm, R, log, g); res = ('wrote' if 221 in b.writes else 'none', g2[4], b.commits)
    except R.Fault as e:
        res = ('fault', str(e)[:60], b.commits)
    ok = res[0] == want and not res[2]          # 팔 220 커밋 없음
    bad += not ok
    print('PASS' if ok else 'FAIL', name, res[:2], 'm', round(S.grip_m(start_grip), 5))
case('grip 1222 (.01901, 실물 거부값) → 1266(.018)', 1222, 'wrote')
case('grip 1244 (.0185) → 안 씀', 1244, 'none')
case('grip 2022 (닫힌 쪽) → 안 씀', 2022, 'none')
case('grip 1222 커밋 안 먹음 → Fault', 1222, 'fault', moves=False)
print('tick .018 =', S.grip_tick(.018), 'FAILS', bad)
sys.exit(1 if bad else 0)
