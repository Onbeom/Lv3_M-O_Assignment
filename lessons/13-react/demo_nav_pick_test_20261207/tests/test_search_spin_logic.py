#!/usr/bin/env python3
"""search_spin.py 12-08 수정 논리 시험(ROS·실물 없음). main() 안의 중첩 함수를 ast로 꺼내 가짜 의존성과 함께 실행한다.
시험: Turn 누적(±180° 넘김), confirm 5/10 기준·그리퍼 자리 허용, face_center, rear_gap, sweep_gap, search_cont(한 장 보이면 멈춰 확인·건너뛰기).
"""
import ast, math, sys, types
from pathlib import Path
import numpy as np

SRC = Path(__file__).resolve().parents[1] / 'pi' / 'search_spin.py'
tree = ast.parse(SRC.read_text())
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
CONST = {}
for n in tree.body:   # 모듈 상수(FOOT 등)
    if isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) and t.id.isupper() for t in n.targets):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), {'np': np, 'math': math}, CONST)
        except Exception:
            pass


def ns_with(names, **env):
    g = dict(math=math, np=np, RUNLOG=[], time=types.SimpleNamespace(monotonic=env.pop('monotonic', lambda: 0.0)), **CONST, **env)
    for nm in names:
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


class Abort(Exception):
    pass


FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


# 1) Turn: 10°씩 돌며 yaw는 ±π로 감김
for sign in (1, -1):
    yaw = [0.3]
    g = ns_with(['Turn'], pose=lambda: (0, 0, yaw[0]))
    tr = g['Turn']()
    for _ in range(36):
        yaw[0] = math.remainder(yaw[0] + sign * math.radians(10), 2 * math.pi)
        d = tr.done()
    check(f'Turn {"왼" if sign > 0 else "오른"}쪽 360° 누적', abs(d - sign * 2 * math.pi) < 1e-9, f'{math.degrees(d):.1f}°')

# 2) confirm
def frames(hit_idx, xy=(1.0, 0.0), extra_rej=None):
    out = []
    for i in range(10):
        f = dict(cam_xy=(0.0, 0.0), candidates=[], rejected=[])
        if i in hit_idx:
            f['candidates'].append(dict(xy=(xy[0] + 0.005 * (i % 3), xy[1]), dist=0.5))
        if extra_rej and i in extra_rej:
            f['rejected'].append(dict(xy=xy, dist=0.4, why=['그리퍼 자리']))
        out.append(f)
    return out

for need, hits, want in ((5, range(5), True), (5, range(4), False), (8, range(7), False), (5, [0, 2, 4, 6, 9], True)):
    fr = frames(list(hits))
    g = ns_with(['confirm'], gather=lambda kind, n=10: fr, a=types.SimpleNamespace(confirm_need=need))
    res, why, _ = g['confirm']('item')
    check(f'confirm 필요 {need}, 같은 자리 {len(list(hits))}장', bool(res) == want, why)
fr = frames([0, 1], extra_rej=range(2, 8))
g = ns_with(['confirm'], gather=lambda kind, n=10: fr, a=types.SimpleNamespace(confirm_need=5))
check('confirm 그리퍼 자리 불허(기본)', g['confirm']('item', near=(1.0, 0.0))[0] is None)
res, why, _ = g['confirm']('item', near=(1.0, 0.0), allow_grip_zone=True)
check('confirm 그리퍼 자리 허용(near 8 cm)', bool(res), why)
res, why, _ = g['confirm']('item', near=(1.5, 0.0), allow_grip_zone=True)
check('confirm 그리퍼 자리 허용이어도 near 밖은 불허', res is None, why)

# 3) face_center: 중첩(pick 안) 함수 → pick 본문에서 꺼냄
pick = NESTED['pick']
fc = next(n for n in ast.walk(pick) if isinstance(n, ast.FunctionDef) and n.name == 'face_center')
g = dict(np=np, math=math, a=types.SimpleNamespace(item='coke250'), **CONST)
exec(compile(ast.Module([fc], []), str(SRC), 'exec'), g)
t2 = g['face_center']((1.0, 0.0), [dict(cam_xy=(0.0, 0.0))])
want = CONST['ITEM_HALF_DEPTH']['coke250'] * CONST['NEAR_FACE_K']
check('face_center 카메라 반대쪽으로 반지름×.8', abs(t2[0] - 1.0 - want) < 1e-9 and abs(t2[1]) < 1e-9, f'{(t2[0] - 1) * 100:.2f} cm')

# 4) rear_gap
FOOT = CONST['FOOT']
for pts, want in (([(FOOT[0] - 0.20, 0.0)], 0.20), ([(FOOT[0] - 0.40, 0.0)], float('inf')), ([(FOOT[0] - 0.1, 0.30)], float('inf')),
                  ([(0.5, 0.0), (-0.1, 0.0)], float('inf'))):
    X = np.array([p[0] for p in pts]); Y = np.array([p[1] for p in pts])
    g = ns_with(['rear_gap'], scan_xy=lambda X=X, Y=Y: (X, Y))
    got = g['rear_gap'](0.25)
    check(f'rear_gap 점 {pts}', (got == want) if want == float('inf') else abs(got - want) < 1e-9, f'{got}')

# 5) sweep_gap: 앞 .28 m 점, 팔 점 없음
X = np.array([0.28]); Y = np.array([0.0])
g = ns_with(['sweep_gap'], scan_xy=lambda: (X, Y), arm_xy=lambda: [])
g90 = g['sweep_gap'](90)[0]; g180 = g['sweep_gap'](180)[0]
check('sweep_gap 앞 .28 m: 90° 여유 ≥ .03', g90 >= 0.03, f'{g90:.3f}')
check('sweep_gap 앞 .28 m: 180° 여유 < .03', g180 < 0.03, f'{g180:.3f}')

# 6) search_cont: 가짜 시계·odom. 한 장에만 후보(200°) → 멈추고 confirm. 첫 의심(90°)은 confirm 실패 → 건너뛰고 계속.
clock = [0.0]; yaw = [0.0]; wz = [0.0]; log = []
def spin(dt):
    clock[0] += dt; yaw[0] = math.remainder(yaw[0] + wz[0] * dt, 2 * math.pi)
def send(v, w):
    wz[0] = w
def stop():
    wz[0] = 0.0; log.append(('stop', round(math.degrees(acc_yaw[0]))))
acc_yaw = [0.0]; prev = [0.0]
def pose():
    acc_yaw[0] += math.remainder(yaw[0] - prev[0], 2 * math.pi); prev[0] = yaw[0]
    return (0.0, 0.0, yaw[0])
frame_no = [0]
def one_frame(last):
    frame_no[0] += 1
    d = math.degrees(acc_yaw[0]) % 360
    cands = []
    if 89 <= d < 91.5:
        cands = [dict(xy=(0.0, 0.6), dist=0.6, width=.05, top=.13)]       # 가짜(다시 보면 없음)
    if 199 <= d < 201.5:
        cands = [dict(xy=(-0.5, -0.2), dist=0.55, width=.05, top=.13)]    # 진짜(한 장만 보임)
    return dict(candidates=cands, cam_xy=(0, 0)), frame_no[0]
confirms = []; PHOTOS = []
def confirm(kind, **kw):
    d = math.degrees(acc_yaw[0]) % 360
    confirms.append(round(d))
    if 195 <= d <= 206:
        return [dict(ok=True)], '6/10장', []
    return None, '10장 중 같은 자리 1장(필요 5)', []
g = ns_with(['search_cont', 'Turn'], monotonic=lambda: clock[0], spin=spin, send=send, stop=stop, pose=pose, check=lambda: None,
            guard_turn=lambda r, d: None, with_limits=lambda k, fn: fn(), one_frame=one_frame, confirm=confirm,
            forward=lambda d: True, front=lambda: 2.0, a=types.SimpleNamespace(rounds=2, search_wz=0.15, fwd=0.3), print=lambda *x, **k: None,
            save_photo=lambda *x, **k: PHOTOS.append(x[0]), target_of=lambda r: None)
r = g['search_cont']('item')
check('search_cont 한 장 보이면 멈춰 확인 → 200°에서 찾음', r is not None and len(confirms) == 2 and 195 <= confirms[-1] <= 206, f'confirm 각도 {confirms}')
check('search_cont 회전은 연속(멈춤은 의심 때만)', len([x for x in log if x[0] == 'stop']) == len(confirms), f'{log}')
check('search_cont 사진: 의심·거절·의심·찾음', PHOTOS == ['suspect', 'reject', 'suspect', 'found'], PHOTOS)

# 7) save_photo: 폴더(CURRENT)·이름 규칙·같은 분 _2·컬러 BGR·깊이 16비트·메타, 디스크 부족이면 안 씀
import tempfile, os, json as _json
from types import SimpleNamespace as NS
import cv2
tmp = tempfile.mkdtemp(prefix='p3photo-')
os.makedirs(os.path.join(tmp, 'photos', 'launch_x')); open(os.path.join(tmp, 'photos', 'CURRENT'), 'w').write(os.path.join(tmp, 'photos', 'launch_x'))
rgb = np.zeros((4, 5, 3), np.uint8); rgb[..., 0] = 200          # 빨강(rgb8)
dep = (np.arange(20, dtype=np.uint16).reshape(4, 5) * 100)
hdr = NS(stamp=NS(sec=1, nanosec=0))
col = NS(height=4, width=5, step=15, encoding='rgb8', data=rgb.tobytes(), header=hdr)
dm = NS(height=4, width=5, step=10, encoding='16UC1', data=dep.tobytes(), header=hdr)
S = dict(color=[col], depth=[dm], info=NS(k=[1.0] * 9), odom=1, js=NS(name=['joint1'], position=[0.1]))
RL = []
g = dict(math=math, np=np, os=os, json=_json, time=__import__('time'), RUNLOG=RL, S=S, spin=lambda t: None,
         stamp_s=lambda m: 1.0, pose=lambda: (0.1, 0.2, 0.3), PHOTO_N=[0],
         a=NS(no_photo=False, item='coke250', orientation='standing'),
         PHOTO_ROOT=os.path.join(tmp, 'photos'), PHOTO_MIN_FREE_MB=1, ITEM_SHORT={'coke250': 'coke'}, print=lambda *x, **k: None)
for nm in ('photo_dir', 'save_photo'):
    exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
n1 = g['save_photo']('suspect', 'item', dict(x=1)); n2 = g['save_photo']('suspect', 'item')
d = os.path.join(tmp, 'photos', 'launch_x')
check('save_photo 이름 coke<동작>_YYMMDDHHMM', bool(n1) and n1.startswith('cokesuspect_') and len(n1.split('_')[1]) == 10, n1)
check('save_photo 같은 분이면 _2', n2 == n1 + '_2', n2)
im = cv2.imread(os.path.join(d, n1 + '.jpg')); de = cv2.imread(os.path.join(d, n1 + '_depth.png'), cv2.IMREAD_UNCHANGED)
check('save_photo 컬러 rgb8→BGR 저장(빨강)', im is not None and im[..., 2].mean() > 150 and im[..., 0].mean() < 60)
check('save_photo 깊이 16비트 그대로', de is not None and de.dtype == np.uint16 and int(de[3, 4]) == 1900)
mj = _json.load(open(os.path.join(d, n1 + '.json')))
check('save_photo 메타(tag·odom·관절)', mj['tag'] == 'suspect' and mj['odom_xyyaw'] == [0.1, 0.2, 0.3] and mj['joints'] == {'joint1': 0.1})
g['PHOTO_MIN_FREE_MB'] = 10 ** 9
check('save_photo 디스크 부족 → 저장 안 함', g['save_photo']('pick') is None)
g['a'] = NS(no_photo=True, item='coke250', orientation='standing'); g['PHOTO_MIN_FREE_MB'] = 1
check('save_photo --no-photo', g['save_photo']('pick') is None)

# 8) hold_wait (Lv3 H1~H3): 전류 초과·60 s·js 끊김 Abort(내려놓기 없음)·effort 없음 20 s·시작/끝 사진
clock = [0.0]; cur = [300.0]; jsdead = [None]; EFF = [True]; SHOTS = []
def spin2(dt):
    clock[0] += dt
    if jsdead[0] is None or clock[0] < jsdead[0]:
        Sh['t']['js'] = clock[0]
Sh = dict(t={'js': 0.0})
def mk():
    g = dict(math=math, sys=sys, time=NS(monotonic=lambda: clock[0]), RUNLOG=[], EFFORT_OK=[True], spin=spin2, S=Sh, Abort=Abort,
             effort_ma=lambda: [cur[0], 100.0, 100.0, 50.0] if EFF[0] else None, a=NS(hold_max=60.0, hold_ma=850.0),
             save_photo=lambda tag, kind, extra=None: SHOTS.append((tag, extra)), print=lambda *x, **k: None)
    exec(compile(ast.Module([NESTED['hold_wait']], []), str(SRC), 'exec'), g)
    return g
g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait 60 s 지나면 끝', r['hold_end'] == 'timeout' and 59.9 <= r['hold_s'] <= 60.3, r)
check('hold_wait H3 시작·끝 사진에 최대 전류·js 나이', [t for t, _ in SHOTS] == ['pick', 'pickend'] and SHOTS[0][1]['peak_ma'] == 300 and 'js_age_s' in SHOTS[1][1], SHOTS)
clock[0] = 0; cur[0] = 900.0; g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait 전류 900 > 850 → 바로 끝', r['hold_end'].startswith('current') and r['hold_s'] <= 0.3, r)
clock[0] = 0; cur[0] = 300.0; jsdead[0] = 5.0; SHOTS = []; g = mk()
try:
    g['hold_wait'](); got = 'no abort'
except Abort as e:
    got = str(e)
r = g['RUNLOG'][-1]
check('hold_wait H1 js 1 s 끊김 → Abort, 내려놓기 없음(끝 사진 없음)', 'joint_states' in got and r['hold_end'] == 'js_lost' and [t for t, _ in SHOTS] == ['pick'], (got, r))
clock[0] = 0; jsdead[0] = None; EFF[0] = False; g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait H2 effort 없음 → 상한 20 s', r['hold_max_s'] == 20.0 and r['hold_end'] == 'timeout' and 19.9 <= r['hold_s'] <= 20.3, r)

print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
