#!/usr/bin/env python3
"""[시연 초안, 12-08] 팔 부드러운 펴기 — OpenCR 직접(bringup·launch 꺼진 상태에서만). 실물 미검증, Lv3 검토 대상.

목표: front(정면, 과제용) = [0, -.27303, 1.10982, -.80752]  ← 촬영 자세 B와 같은 팔 모양, j1만 정면(0)
      capture(촬영 B 왼쪽) = [1.333, -.27303, 1.10982, -.80752]
관절 순서는 v13m 펴기와 같다: (j3가 80°보다 많이 접혀 있으면 j3→80°) → j4 → j3 → j2 → j1.
v13m과 다른 점(멈칫 제거):
  - 관절마다 목표를 한 번만 보내고, 서보 자체 속도 프로파일(--vel/--acc, 속도 기반 모드)로 가속·감속한다.
  - 앞 관절이 75% 가면(또는 40 tick 남으면) 다음 관절을 바로 시작한다(도착·정착 대기 없음).
  - 55 tick 경유점·4 tick 처짐 보상·dwell 없음. 끝에 처짐이 8 tick 넘게 남은 관절만 한 번 보정(≤30 tick).
감시(위반 시 그 자리 hold = 현재 위치를 목표로, 토크 유지, 종료 2):
  전류 > --current-limit-ma(기본 900), 움직일 관절이 1.5 s 동안 2 tick 미만 변화(목표까지 30 tick 넘게 남음),
  예상 속도의 2.5배 초과(시간 기반 모드 대비), 통신 오류(쓰기 중단), Ctrl+C.
쓰지 않는 것: 토크(149/199), 바퀴(150-170), 그리퍼 커밋(221). 영수증·state 잠금은 쓰지 않는다(사용자 12-08 시연 지시).
현재 위치가 이미 목표면 아무 관절도 움직이지 않고 끝난다. B ↔ 정면 전환도 같은 도구(j1만 움직임).
Lv3 DEMO-FRONT-SMOOTH-01 조건(12-08):
  S1 끝 오차: 보정 뒤 모든 관절 |목표−현재| ≤ 12 tick이 아니면 hold·stopped·종료 2.
  S2 Drive Mode: ~/p3_demo_search/drive_mode_evidence.json(v13m 실물 breakaway 표)에서 관절 4개 모두 velocity_based여야 커밋.
  S3 시작 전 사람이 배터리 전압을 입력(≥12.0 V), 보고서에 기록.
  S4 stopped가 나면 reports/SMOOTH_STOPPED.lock을 만들고, 이 파일이 있으면 실행 거부(재시도 금지, Lv3 판단 뒤 사람이 지움).
     수동 대체는 보관본 unfold_only_v13m.sh만.
  첫 실물 vel 12·acc 4. --mode overlap(75%)은 F 경로 FCL 통과 때만, 아니면 sequential(앞 관절 ≤12 tick 도착 즉시 다음, dwell 0).
"""
import argparse, json, math, sys, time
from pathlib import Path

V13M = Path.home() / 'p3_capture_release_v13m'
sys.path.insert(0, str(V13M))

SHAPE = [-0.27303, 1.10982, -0.80752]                      # 촬영 B의 j2~j4 (FCL·전류 실측 있는 모양)
TARGETS = {'front': [0.0] + SHAPE, 'capture': [1.333] + SHAPE}
PRE_Q3_DEG = 80.0
TICK = 4096 / (2 * math.pi)
MA_PER_UNIT = 2.69
TICKS_PER_S_PER_VEL = 0.229 * 4096 / 60                     # 속도 기반: vel 1 = 0.229 rpm


def to_tick(q, off):
    return int(round((q + off) * TICK + 2048))


def to_logical(t, off):
    return (t - 2048) / TICK - off


def phases_from(present, target, off):
    """[(관절 번호, 목표 tick)] — v13m 순서, 3 tick 이하 차이는 건너뜀."""
    out = []
    pre = to_tick(math.radians(PRE_Q3_DEG), off[2])
    if present[2] > pre and target[2] < pre:
        out.append((2, pre))
    for j in (3, 2, 1, 0):
        out.append((j, target[j]))
    cur = list(present[:4]); res = []
    for j, t in out:
        if abs(t - cur[j]) > 3:
            res.append((j, t)); cur[j] = t
    return res


class Hold(Exception):
    pass


class Arm:
    def __init__(self, bus, RCM, log):
        self.bus, self.R, self.log = bus, RCM, log
        self.gripper_goal = None

    def present(self):
        return [self.bus.read(a, 4) for a in self.R.PRESENT]

    def currents(self):
        return [self.bus.read(a, 2) for a in self.R.CURRENT]

    def read_goals(self):
        R = self.R
        for a, s in zip(R.GOAL, R.SENTINEL):
            self.bus.write(a, 4, s)
        self.bus.write(222, 1, 1)
        g = [self.bus.read(a, 4) for a in R.GOAL]
        if any(x == s for x, s in zip(g, R.SENTINEL)) or any(not 0 <= x <= 4095 for x in g):
            raise R.Fault('goal read-back not fresh / out of range: ' + str(g))
        return g

    def window(self):
        hb = self.bus.read(19, 1)
        self.bus.write(19, 1, (hb + 1) % 256)
        t0 = time.monotonic()
        while time.monotonic() - t0 < .2:
            if self.bus.read(15, 1) == 1:
                return t0
            time.sleep(.005)
        raise self.R.Fault('heartbeat window did not open')

    def in_window(self, t0):
        if time.monotonic() - t0 > self.R.WINDOW_S:
            raise self.R.Fault('heartbeat window expired before trigger')

    def set_profiles(self, vel, acc):
        R = self.R
        for a in R.ACC:
            self.bus.write(a, 4, acc)
        for a in R.VEL:
            self.bus.write(a, 4, vel)
        t0 = self.window(); self.bus.write(304, 1, 1); self.bus.write(328, 1, 1); self.in_window(t0)
        for a in R.ACC + R.VEL:
            self.bus.write(a, 4, R.PROFILE_SENTINEL)
        self.bus.write(306, 1, 1); self.bus.write(330, 1, 1)
        got_a = [self.bus.read(a, 4) for a in R.ACC]; got_v = [self.bus.read(a, 4) for a in R.VEL]
        if got_a != [acc] * 4 or got_v != [vel] * 4:
            raise R.Fault(f'profile not applied acc={got_a} vel={got_v}')

    def commit(self, goal, verify=True):
        for a, v in zip(self.R.GOAL[:4], goal):
            self.bus.write(a, 4, int(v))
        t0 = self.window(); self.bus.write(220, 1, 1); self.in_window(t0)
        if verify:
            g = self.read_goals()
            if g[:4] != [int(v) for v in goal]:
                raise self.R.Fault(f'goal commit not reflected: wanted {goal} got {g[:4]}')
            if self.gripper_goal is not None and abs(g[4] - self.gripper_goal) > 3:
                raise self.R.Fault('gripper goal changed unexpectedly')


DEMO = Path.home() / 'p3_demo_search'
STOP_LOCK = DEMO / 'reports' / 'SMOOTH_STOPPED.lock'
END_TOL = 12


def drive_mode_ok():
    p = DEMO / 'drive_mode_evidence.json'
    try:
        d = json.loads(p.read_text())
    except Exception as e:  # noqa: BLE001
        return False, f'근거 파일 없음/읽기 실패 {p}: {e!r}'
    bad = [j for j in '1234' if not (d.get('joints', {}).get(j) or {}).get('velocity_based')]
    return (not bad), (f'관절 {bad} 속도 기반 근거 없음' if bad else 'joints 1-4 velocity_based')


def run(arm, R, off, target_q, vel, acc, limit_ma, log, mode='sequential'):
    if arm.bus.read(14, 1) != 0:
        raise R.Fault('firmware debug_mode on')
    if arm.bus.read(16, 1) != 1:
        raise R.Fault('manipulator not connected')
    if arm.bus.read(199, 1) != 1:
        raise R.Fault('arm torque not all ON')
    if arm.bus.read(15, 1) != 0:
        raise R.Fault('another heartbeat source is active (launch still running?)')
    p = arm.present(); g = arm.read_goals(); arm.gripper_goal = g[4]
    gap = [abs(a - b) for a, b in zip(g[:4], p[:4])]
    if max(gap) > 60:
        raise R.Fault(f'held goal far from present {gap} ticks; writing nothing')
    target = [to_tick(q, o) for q, o in zip(target_q, off)]
    ph = phases_from(p, target, off)
    log('start', present=p[:4], held_goal=g[:4], target=target, phases=[(j + 1, t) for j, t in ph])
    if not ph:
        log('already_at_target'); return p
    arm.set_profiles(vel, acc)
    speed = vel * TICKS_PER_S_PER_VEL
    goal = list(g[:4])
    k = 0; started = {}
    total = sum(abs(t - p[j]) for j, t in ph)
    deadline = time.monotonic() + total / speed * 2.0 + 6.0

    def start_phase(i, now_p):
        j, t = ph[i]
        goal[j] = t; arm.commit(goal)
        started[i] = dict(j=j, t=t, s=now_p[j], last=now_p[j], last_t=time.monotonic(), prev=(now_p[j], time.monotonic()))
        log('phase', n=i + 1, joint=j + 1, frm=now_p[j], to=t)

    def hold(reason):
        try:
            cur = arm.present()[:4]; arm.commit(cur); log('held_at_present', reason=reason, present=cur)
        except R.CommFault:
            raise
        except Exception as e:  # noqa: BLE001
            log('hold_failed', reason=reason, error=repr(e))
        raise Hold(reason)

    try:
        start_phase(0, p)
        while True:
            p = arm.present(); c = arm.currents(); now = time.monotonic()
            ma = [round(x * MA_PER_UNIT) for x in c]
            if any(abs(x) > limit_ma for x in ma[:4]):
                hold(f'current {ma} mA > {limit_ma}')
            for i, s in started.items():
                j = s['j']; rem = s['t'] - p[j]
                pp, pt = s['prev']
                if now - pt > .15:
                    v = abs(p[j] - pp) / (now - pt)
                    if v > 2.5 * speed + 40:
                        hold(f'joint{j + 1} speed {v:.0f} tick/s > 2.5x expected {speed:.0f}')
                    s['prev'] = (p[j], now)
                if abs(p[j] - s['last']) >= 2:
                    s['last'], s['last_t'] = p[j], now
                elif abs(rem) > 30 and now - s['last_t'] > 1.5:
                    hold(f'joint{j + 1} stalled {rem} ticks from target (current {ma[j]} mA)')
            if k + 1 < len(ph):
                s = started[k]; span = s['t'] - s['s']
                done = (p[s['j']] - s['s']) / span if span else 1.0
                go = (done >= .75 or abs(s['t'] - p[s['j']]) <= 40) if mode == 'overlap' else abs(s['t'] - p[s['j']]) <= END_TOL
                if go:
                    k += 1; start_phase(k, p)
            else:
                err = [t - x for t, x in zip(target, p[:4])]
                moving = any(now - s['last_t'] < .4 for s in started.values())
                if all(abs(e) <= 12 for e in err) or not moving:
                    break
            if now > deadline:
                hold('did not arrive in time')
            time.sleep(.02)
        # 처짐(P 서보) 한 번만 보정: 목표에서 8 tick 넘게 모자란 관절만, ≤30 tick
        time.sleep(.3); p = arm.present()
        err = [t - x for t, x in zip(target, p[:4])]
        if any(abs(e) > 8 for e in err):
            g2 = [t + (max(-30, min(30, e)) if abs(e) > 8 else 0) for t, e in zip(target, err)]
            arm.commit(g2); log('sag_correction', err=err, goal=g2); time.sleep(1.0); p = arm.present()
        err = [t - x for t, x in zip(target, p[:4])]
        if any(abs(e) > END_TOL for e in err):          # S1: 막혀 모자란 채 '도착' 처리 금지
            hold(f'end error {err} ticks > {END_TOL} after one sag correction')
        log('done', present=p[:4], err=[t - x for t, x in zip(target, p[:4])],
            logical=[round(to_logical(t, o), 4) for t, o in zip(p[:4], off)], current_ma=[round(x * MA_PER_UNIT) for x in arm.currents()])
        return p
    except KeyboardInterrupt:
        hold('Ctrl+C')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--to', choices=sorted(TARGETS), required=True)
    ap.add_argument('--vel', type=int, default=12, help='서보 프로파일 속도(0.229 rpm 단위, 12≈16°/s; v13m은 8). Lv3: 첫 실물 12')
    ap.add_argument('--mode', choices=['sequential', 'overlap'], default='sequential',
                    help='sequential: 앞 관절 ≤12 tick 도착 즉시 다음(dwell 0). overlap: 75%%에서 다음(F 경로 FCL 통과 때만)')
    ap.add_argument('--acc', type=int, default=4, help='서보 프로파일 가속(214.6 rev/min² 단위; v13m은 3)')
    ap.add_argument('--current-limit-ma', type=float, default=900.)
    ap.add_argument('--device', default='/dev/opencr')
    a = ap.parse_args(argv)
    if not (4 <= a.vel <= 16 and 2 <= a.acc <= 6):
        raise SystemExit('vel 4..16, acc 2..6 만 허용')
    if STOP_LOCK.exists():
        raise SystemExit(f'이전 실행이 정지로 끝남({STOP_LOCK}). 재시도 금지: 보고서를 Lv3에 보내 판단을 받은 뒤 사람이 이 파일을 지우세요. '
                         '수동 대체는 unfold_only_v13m.sh만.')
    ok, why = drive_mode_ok()
    if not ok:
        raise SystemExit('Drive Mode 근거 부족 → 쓰지 않음: ' + why)
    try:
        volt = float(input('배터리 전압(V)을 멀티미터/충전기 표시로 확인해 입력: ').strip())
    except (ValueError, EOFError):
        raise SystemExit('전압 입력 없음 → 중단')
    if volt < 12.0:
        raise SystemExit(f'배터리 {volt} V < 12.0 V → 충전 뒤 실행')
    import r6_capture_move as RCM
    from r6_pose_operator import idle_robot, load_reviewed_sdk
    from opencr_readonly import serial_users, exclusive
    poses = json.loads((Path.home() / 'arm_poses.json').read_text())
    off = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    idle_robot()
    device = RCM.same_device(a.device)
    if serial_users(device):
        raise SystemExit('OpenCR 포트를 다른 프로그램이 쓰는 중(launch를 먼저 끄세요)')
    sdk, _ = load_reviewed_sdk(V13M / 'reviewed_sdk_sources.json')
    events = []

    def log(kind, **kw):
        events.append(dict(t=round(time.monotonic(), 3), kind=kind, **kw)); print(kind, json.dumps(kw, ensure_ascii=False), flush=True)

    print(f'팔 → {a.to} {TARGETS[a.to]} (vel {a.vel}, acc {a.acc}, {a.mode}). Drive Mode: {why}. 이상하면 Ctrl+C = 그 자리 정지(토크 유지).', flush=True)
    port = None; locked = False; status = 'failed'; err = None
    try:
        port = sdk.PortHandler(device)
        if not port.setBaudRate(1000000):
            raise RuntimeError('serial open/baud failed')
        exclusive(port, True); locked = True
        bus = RCM.Bus(port, sdk.PacketHandler(2.0))
        run(Arm(bus, RCM, log), RCM, off, TARGETS[a.to], a.vel, a.acc, a.current_limit_ma, log, a.mode)
        status = 'reached'
    except BaseException as e:  # noqa: BLE001
        err = repr(e); status = 'stopped'
    finally:
        if port is not None:
            try:
                if locked:
                    exclusive(port, False)
            finally:
                port.closePort()
    out = Path.home() / 'p3_demo_search' / 'reports'; out.mkdir(parents=True, exist_ok=True)
    path = out / time.strftime(f'smooth_{a.to}_%Y%m%dT%H%M%S.json')
    path.write_text(json.dumps(dict(status=status, error=err, to=a.to, vel=a.vel, acc=a.acc, mode=a.mode, battery_v_operator=volt,
                                    drive_mode=why, events=events), indent=1, ensure_ascii=False))
    if status != 'reached':
        STOP_LOCK.write_text(json.dumps(dict(report=str(path), error=err, t=time.strftime('%Y-%m-%dT%H:%M:%S')), ensure_ascii=False))
    print(json.dumps(dict(status=status, error=err, report=str(path)), ensure_ascii=False))
    if status != 'reached':
        print('완료 안 됨. 팔은 토크 ON으로 그 자리를 유지합니다. 전원·토크를 끄지 말고 받칠 준비를 하세요. '
              f'재시도 금지: 보고서 {path}를 Lv3에 보내 판단을 받습니다(잠금 {STOP_LOCK}).')
    return 0 if status == 'reached' else 2


if __name__ == '__main__':
    sys.exit(main())
