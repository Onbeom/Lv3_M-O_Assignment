#!/usr/bin/env python3
"""Lv3 DEMO-FRONT-SMOOTH-01 F 계산 (PC 모형만, 실물 0).

smooth_arm_move.py의 실제 움직임을 서보 사다리꼴 프로파일(vel·acc, 속도 기반) 시간 모형으로 만들고,
매 순간의 동시 자세를 관절 변화 ≤3°마다 FCL로 검사한다. 검사기는 C5(capture_move_plan_v2)와 같다:
  - 라이다 75/83/91 mm 세 가지 모두 통과해야 함
  - 시작 때 닿아 있던 받침 쌍은 떨어지기만, 라이다 시작 접촉은 L3-15 승인 3쌍만(관절1 전에 10 mm 이상)
  - 그 밖의 모든 쌍 ≥10 mm, 새 접촉 없음, 끝 자세 ≥10 mm
시작값: 접힘 실측 [2969,966,3361,1553](12-08 v13m 로그), [3501,945,3557,2374](0-EQ+ 시작값). 목표 front·capture.
겹침(75% 또는 40 tick 남으면 다음 관절)과 순차(앞 관절 ≤12 tick 도착 즉시 다음, dwell 0) 둘 다 계산.
추가: front↔capture 전환(j1만).
사용: python3 front_smooth_fcl.py <새 out_dir> [--vel 12] [--acc 4] [--workers 8]
"""
import argparse, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))           # lessons/13-react
sys.path.insert(0, str(HERE / 'pi'))
import capture_move_plan_v2 as P2               # noqa: E402
import capture_move_plan as P1                  # noqa: E402
import capture_lidar_measured as LV1            # noqa: E402
import capture_limits_fcl as F                  # noqa: E402
import smooth_arm_move as SM                    # noqa: E402

OFF = list(P1.OFFSETS)
STARTS = {'fold_0812': [2969, 966, 3361, 1553], 'fold_0EQ': [3501, 945, 3557, 2374],
          'fold_1208': [3411, 709, 3497, 2553]}       # 12-08 11:20 실물 시작값(1회째 정지 보고)
ACC_TICKS_PER_S2_PER_UNIT = 214.577 * 4096 / 3600.0      # rev/min² → tick/s²
MAX_STEP_TICKS = 3.0 / 360 * 4096                        # 3° ≈ 34 tick


def profile(d, v, a):
    """사다리꼴(또는 삼각) 위치 함수와 총 시간. d = 이동 tick(부호 포함)."""
    D = abs(d); s = 1 if d >= 0 else -1
    if D == 0:
        return (lambda t: 0.0), 0.0
    ta = v / a
    if a * ta * ta >= D:                       # 삼각
        ta = math.sqrt(D / a); T = 2 * ta; vp = a * ta
    else:
        T = ta * 2 + (D - a * ta * ta) / v; vp = v

    def f(t):
        if t <= 0:
            return 0.0
        if t >= T:
            return s * D
        if t < ta:
            return s * 0.5 * a * t * t
        if t > T - ta:
            r = T - t
            return s * (D - 0.5 * a * r * r)
        return s * (0.5 * a * ta * ta + vp * (t - ta))
    return f, T


def timeline(start, target, vel, acc, overlap, sag=0):
    """smooth_arm_move의 단계별 커밋 시각을 모형으로 → 시간 t의 관절 tick 함수. 한 관절에 새 목표가 오면 그 시점 위치에서 새 사다리꼴."""
    ph = SM.phases_from(start + [0], target, [o for o in OFF])
    v = vel * SM.TICKS_PER_S_PER_VEL; a = acc * ACC_TICKS_PER_S2_PER_UNIT
    segs = []                                   # (joint, t0, from, f, T)
    pos_at = lambda j, t: next((s[2] + s[3](t - s[1]) for s in reversed(segs) if s[0] == j and t >= s[1]), start[j])
    t = 0.0
    for i, (j, tgt) in enumerate(ph):
        p0 = pos_at(j, t)
        d = tgt - p0
        d_eff = d - (1 if d > 0 else -1) * min(sag, abs(d))     # 처짐: sag tick 모자란 채 멈춤(보수적, 바이어스 효과 무시)
        f, T = profile(d_eff, v, a)
        segs.append((j, t, p0, f, T))
        tgt = p0 + d_eff
        if i + 1 < len(ph):                     # 다음 커밋 시각
            if overlap:
                tt = t
                while True:
                    tt += 0.005
                    cur = p0 + f(tt - t)
                    done = (cur - p0) / (tgt - p0) if tgt != p0 else 1
                    if done >= .75 or abs(tgt - cur) <= 40 or tt - t > T:
                        break
            else:
                tt = t
                while abs(tgt - (p0 + f(tt - t))) > 12 and tt - t <= T:
                    tt += 0.005
                if sag:
                    tt = t + T + SM.SETTLE_S                    # 멈춤 확인 뒤 다음 관절
            t = tt
    if sag:                                     # 끝 보정: 모든 관절 목표로(동시)
        t = max(s[1] + s[4] for s in segs) + .3
        for j in range(4):
            p0 = pos_at(j, t)
            f, T = profile(target[j] - p0, v, a)
            segs.append((j, t, p0, f, T))
    end = max(s[1] + s[4] for s in segs)
    return ph, (lambda tt: [pos_at(j, tt) for j in range(4)]), end, [(j + 1, round(t0, 3)) for j, t0, *_ in segs]


def samples_of(start, target, vel, acc, overlap, sag=0):
    ph, at, end, commits = timeline(start, target, vel, acc, overlap, sag)
    out = [('start', tuple(start), True)]; last = list(map(float, start)); t = 0.0
    while t < end:
        t2 = min(end, t + 0.01)
        q = at(t2)
        if max(abs(x - y) for x, y in zip(q, last)) >= MAX_STEP_TICKS or t2 >= end:
            out.append((f't={t2:.2f}', tuple(int(round(x)) for x in q), False)); last = q
        t = t2
    return out, dict(phases=[(j + 1, tt) for j, tt in ph], commits_t=commits, duration_s=round(end, 2))


def run_case(ex, urdfs, start, target, vel, acc, overlap, sag=0):
    samples, info = samples_of(start, target, vel, acc, overlap, sag)
    qs = [[P1.to_raw(t) - o for t, o in zip(ticks, OFF)] for _, ticks, _ in samples]
    first_j1 = next((i for i, (_, t, _) in enumerate(samples) if i and t[0] != start[0]), len(samples))
    per = {}
    for name, u in urdfs.items():
        rows = list(ex.map(P2.check_pose, [(u, q) for q in qs], chunksize=2))
        c0, eng, problems = P2.evaluate(samples, rows, first_j1)
        per[name] = dict(ok=not problems, n_problems=len(problems), problems=problems[:10], start_contacts=c0, start_engaged=eng,
                         final_min_clearance_m=round(min(rows[-1][0].values()), 4),
                         final_min_pair=min(rows[-1][0], key=rows[-1][0].get),
                         path_min_after_release_m=round(min(min(r.values()) for r, _ in rows[max(1, first_j1):]), 4) if first_j1 < len(rows) else None)
    load = P1.load_summary(samples)
    return dict(ok=all(v['ok'] for v in per.values()), n_samples=len(samples), first_joint1_sample=first_j1,
                max_expected_current_ma=load['max_expected_current_ma'], lidar_cases=per, **info)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir')
    ap.add_argument('--vel', type=int, default=12); ap.add_argument('--acc', type=int, default=4)
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--starts', default=','.join(STARTS), help='쉼표 구분 시작값 이름')
    ap.add_argument('--sags', default='0', help='쉼표 구분 처짐 tick(0=모자람 없음)')
    ap.add_argument('--no-j1-swap', action='store_true')
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    urdfs = {}
    for mm in P2.LIDAR_MM:
        u = out / f'robot_lidar_{int(mm)}mm.urdf'
        geo = LV1.make_urdf(u, mm / 1000)
        P2._URDF_GEO[str(u)] = P2.lidar_geometry(geo)
        urdfs[f'lidar_{int(mm)}mm'] = u
    tgt = {k: [SM.to_tick(q, o) for q, o in zip(v, OFF)] for k, v in SM.TARGETS.items()}
    res = dict(vel=a.vel, acc=a.acc, targets_ticks=tgt, starts=STARTS, source_sha256=F.sha(__file__),
               smooth_arm_move_sha256=F.sha(HERE / 'pi/smooth_arm_move.py'), cases={})
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        sags = [int(x) for x in a.sags.split(',')]
        cases = [(f'{s}->{k}|{"overlap75" if ov else "sequential"}|sag{g}', STARTS[s], tgt[k], ov, g)
                 for s in a.starts.split(',') for g in sags for k in ('front', 'capture') for ov in (True, False)]
        if not a.no_j1_swap:
            cases += [('capture->front|j1', tgt['capture'], tgt['front'], True, 0), ('front->capture|j1', tgt['front'], tgt['capture'], True, 0)]
        res['sags'] = sags
        for name, s, t, ov, g in cases:
            r = run_case(ex, urdfs, list(s), list(t), a.vel, a.acc, ov, g)
            res['cases'][name] = r
            print(name, 'OK' if r['ok'] else 'FAIL', f"{r['duration_s']}s", 'samples', r['n_samples'], 'I', r['max_expected_current_ma'],
                  {k: (v['n_problems'], v['final_min_clearance_m'], v['path_min_after_release_m'], v['problems'][:1]) for k, v in r['lidar_cases'].items()},
                  flush=True)
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
