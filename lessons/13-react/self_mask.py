#!/usr/bin/env python3
"""라이다 각도별 몸 마스크 만들기 (PC에서 실행, 로봇은 가만히).

왜: lidar_explore는 0.22 m 안쪽을 전부 '몸'으로 보고 버림(--self-filter). 그런데 차체 옆 끝은 라이다에서
약 0.16 m라, 옆으로 0.16~0.22 m까지 붙은 벽은 안 보임(실물 2차 364 s: 0.23 m @ -54°까지 접근).
몸·팔·지지대가 실제로 찍히는 각도만 그 거리까지 버리고, 나머지 각도는 라이다 최소 거리까지 보게 함.

만들기(주변 0.5 m 안을 비우고, 팔은 주행 자세(home), 로봇은 정지):
  python3 self_mask.py capture --out ~/self_mask.json            # /scan 50장(약 5 s)
  python3 self_mask.py show ~/self_mask.json                       # 막는 각도 표
  python3 self_mask.py check ~/self_mask.json                      # 같은 자리 새 스캔에 적용 → 헛 근접(0.27 m 미만) 비율, 0%여야 합격
  (권장) 로봇을 제자리에서 약 90° 돌려 capture --out ~/self_mask_b.json 후
  python3 self_mask.py compare ~/self_mask.json ~/self_mask_b.json  # 양쪽에 같은 구간(거리 차 0.03 m 안)만 몸
쓰기:
  python3 lidar_explore.py --self-mask ~/self_mask.json ...

마스크 = 각 빔에서 '몸으로 찍힌 거리(clear 미만)'가 충분히 자주(--min-hit) 나오면 그 최대값 + margin,
이웃 빔 ±dilate까지 넓힘. 몸이 안 찍힌 빔은 0(= --mask-min-r 0.12만 적용).
주변이 덜 비었으면(0.30~0.50 m에 뭔가 있음) 저장하지 않고 그 각도를 알려 줌.
팔 자세가 바뀌면(집기 중 등) 마스크가 맞지 않음 → 주행(home) 자세 전용.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

BODY_MAX = 0.30      # 몸·팔이 이보다 멀리 찍힐 수는 없음(라이다 기준 차체 앞 끝 0.15, 뒤 0.18, 옆 0.16, 대각 약 0.24)
CLEAR = 0.50         # 만들 때 이 안쪽은 비워 둬야 함


def build_mask(scans, range_min, margin=0.02, min_hit=0.3, dilate=1, body_max=BODY_MAX, clear=CLEAR):
    """scans: (N, B) 거리 배열(inf/nan 가능). 반환 (mask(B), 문제 빔 인덱스 목록)."""
    r = np.asarray(scans, dtype=np.float64)
    ok = np.isfinite(r) & (r > range_min)
    body = ok & (r <= body_max)
    gap = ok & (r > body_max) & (r < clear)                   # 몸도 아니고 주변도 아님 → 덜 비움
    bad = np.nonzero(gap.mean(axis=0) >= min_hit)[0].tolist()
    hit = body.mean(axis=0) >= min_hit
    rb = np.where(body, r, -np.inf).max(axis=0)
    m = np.where(hit, rb + margin, 0.0)
    if dilate > 0:
        B = len(m)
        out = m.copy()
        for k in range(1, dilate + 1):
            out = np.maximum(out, np.maximum(np.roll(m, k), np.roll(m, -k)))   # 360° 스캔이라 끝이 이어짐
        m = out
    return m, bad


class SelfMask:
    """lidar_explore에서 씀: 스캔 메시지 → 빔별 최소 유효 거리 lo."""

    def __init__(self, path, min_r=0.12):
        # min_r: 마스크 밖 빔도 이보다 가까운 값은 버림. 라이다(base_link x -0.024)에서 차체 가장자리까지 최소 약 0.15 m라
        # 바깥 물체가 이 안에 있을 수 없음 → LDS range_min(0.05) 근처 잡음만 거름.
        self.min_r = float(min_r)
        d = json.loads(Path(path).expanduser().read_text())
        self.angle_min, self.inc = float(d['angle_min']), float(d['angle_increment'])
        self.mask = np.asarray(d['mask'], dtype=np.float32)
        self.path = str(path)
        self.arm = d.get('arm', '')
        self._key = None
        self._lo = None

    def lo(self, s, fallback):
        """빔별 하한. 스캔 모양이 마스크와 다르면 각도로 가장 가까운 마스크 빔을 씀."""
        n = len(s.ranges)
        key = (n, round(s.angle_min, 6), round(s.angle_increment, 8), float(s.range_min))
        if key != self._key:
            ang = s.angle_min + np.arange(n) * s.angle_increment
            idx = np.round(((ang - self.angle_min) % (2 * math.pi)) / self.inc).astype(int) % len(self.mask)
            if abs(len(self.mask) * self.inc - 2 * math.pi) > 2 * self.inc:      # 360°가 아닌 스캔이면 범위 밖은 기본값
                rel = ang - self.angle_min
                inside = (rel >= -self.inc / 2) & (rel <= (len(self.mask) - 0.5) * self.inc)
                m = np.where(inside, self.mask[np.clip(idx, 0, len(self.mask) - 1)], fallback)
            else:
                m = self.mask[idx]
            self._lo = np.maximum(np.maximum(m, s.range_min), self.min_r).astype(np.float32)
            self._key = key
        return self._lo


def table(mask, angle_min, inc):
    """연속으로 막힌 구간 목록: (시작°, 끝°, 최대 m)."""
    rows, cur = [], None
    for i, v in enumerate(mask):
        a = math.degrees(angle_min + i * inc)
        a = (a + 180) % 360 - 180
        if v > 0:
            if cur is None:
                cur = [a, a, v]
            else:
                cur[1], cur[2] = a, max(cur[2], v)
        elif cur is not None:
            rows.append(cur)
            cur = None
    if cur is not None:
        rows.append(cur)
    # 360° 스캔에서 첫 빔과 마지막 빔이 둘 다 막혀 있으면 이어진 한 구간이라 합침(표시만)
    if len(rows) >= 2 and mask[0] > 0 and mask[-1] > 0 and abs(len(mask) * inc - 2 * math.pi) <= 2 * inc:
        first, last = rows[0], rows[-1]
        rows = [[last[0], first[1], max(first[2], last[2])]] + rows[1:-1]
    return rows


def get_scans(topic, n, timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node('self_mask_capture')
    got = []

    def cb(m):
        got.append(m)

    node.create_subscription(LaserScan, topic, cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while len(got) < n and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if len(got) < max(10, n // 2):
        sys.exit(f'/scan을 {len(got)}장만 받음({timeout:.0f} s) — Pi bringup·도메인 확인')
    first = got[0]
    return first, [m for m in got if len(m.ranges) == len(first.ranges)]


def near_check(sm, msgs, near=0.27, half_deg=90.0, front_offset_deg=0.0):
    """마스크 적용 뒤 ±half_deg의 3번째 최소 거리(lidar_explore sector_near와 같은 방식)가 near 미만인 스캔 비율.
    반환 (비율, [(거리, 각도°)...] 걸린 스캔들)."""
    hits = []
    for m in msgs:
        r = np.asarray(m.ranges, dtype=np.float64)
        lo = sm.lo(m, 0.22)
        ang = m.angle_min + np.arange(len(r)) * m.angle_increment - math.radians(front_offset_deg)
        d = np.degrees(np.arctan2(np.sin(ang), np.cos(ang)))
        ok = np.isfinite(r) & (r > lo) & (r <= m.range_max) & (np.abs(d) <= half_deg)
        idx = np.nonzero(ok)[0]
        if len(idx) < 3:
            continue
        k = idx[np.argsort(r[idx])[2]]
        if r[k] < near:
            hits.append((float(r[k]), float(d[k])))
    return len(hits) / max(1, len(msgs)), hits


def compare(fa, fb, tol=0.03, edge=1):
    """두 마스크(같은 빔 배치 가정, 아니면 각도 매핑) 비교. 반환 (몸 구간, 한쪽에만 있는 구간) — 각 (시작°, 끝°, a m, b m)."""
    da, db = (json.loads(Path(f).expanduser().read_text()) for f in (fa, fb))
    ma = np.asarray(da['mask'])
    n = len(ma)
    angs = da['angle_min'] + np.arange(n) * da['angle_increment']
    ib = np.round(((angs - db['angle_min']) % (2 * math.pi)) / db['angle_increment']).astype(int) % len(db['mask'])
    mb = np.asarray(db['mask'])[ib]
    same = (ma > 0) & (mb > 0) & (np.abs(ma - mb) <= tol)
    odd = ((ma > 0) | (mb > 0)) & ~same
    # 구간 가장자리 빔 1개 차이는 물체가 아님(LDS 빔 수가 398/399로 바뀌어 각도 격자가 약 1° 밀림) →
    # 한쪽에만 있는 빔이라도 다른 쪽 ±edge 빔 안에 거리 차 tol 이내 몸 빔이 있으면 같은 것으로 봄
    for i in np.nonzero(odd)[0]:
        va = ma[i] if ma[i] > 0 else None
        vb = mb[i] if mb[i] > 0 else None
        nb = [(i + k) % n for k in range(-edge, edge + 1)]
        if va is not None and vb is None and any(mb[j] > 0 and abs(mb[j] - va) <= tol for j in nb):
            odd[i] = False
        elif vb is not None and va is None and any(ma[j] > 0 and abs(ma[j] - vb) <= tol for j in nb):
            odd[i] = False
    def runs(sel):
        out, cur = [], None
        for i in range(n):
            a = (math.degrees(angs[i]) + 180) % 360 - 180
            if sel[i]:
                if cur is None:
                    cur = [a, a, ma[i], mb[i]]
                else:
                    cur[1], cur[2], cur[3] = a, max(cur[2], ma[i]), max(cur[3], mb[i])
            elif cur is not None:
                out.append(cur)
                cur = None
        if cur is not None:
            out.append(cur)
        return out
    return runs(same), runs(odd)


def capture(a):
    first, same = get_scans(a.topic, a.n, a.timeout)
    scans = np.array([np.asarray(m.ranges, dtype=np.float64) for m in same])
    mask, bad = build_mask(scans, first.range_min, a.margin, a.min_hit, a.dilate)
    if bad:
        degs = sorted({round((math.degrees(first.angle_min + i * first.angle_increment) + 180) % 360 - 180) for i in bad})
        sys.exit(f'주변이 덜 비었음: {BODY_MAX:.2f}~{CLEAR:.2f} m에 뭔가 있는 각도 {degs[:30]}{" …" if len(degs) > 30 else ""} '
                 f'→ 치우고 다시(저장 안 함)')
    out = Path(a.out).expanduser()
    d = dict(created=time.strftime('%Y-%m-%d %H:%M:%S'), scans=len(same), frame=first.header.frame_id,
             angle_min=first.angle_min, angle_increment=first.angle_increment, range_min=first.range_min,
             margin=a.margin, min_hit=a.min_hit, dilate=a.dilate, arm=a.arm,
             mask=[round(float(v), 3) for v in mask])
    out.write_text(json.dumps(d, ensure_ascii=False))
    print(f'저장 {out} (스캔 {len(same)}장, 빔 {len(mask)}개, 막는 빔 {int((mask > 0).sum())}개)')
    show_rows(mask, first.angle_min, first.angle_increment)


def show_rows(mask, angle_min, inc):
    rows = table(mask, angle_min, inc)
    if not rows:
        print('몸이 찍힌 각도 없음(마스크 0) — 모든 각도에 --mask-min-r(0.12)만 적용')
    for s, e, v in rows:
        print(f'  {s:7.1f}° ~ {e:7.1f}°  {v:.3f} m 안쪽 무시')
    print('그 밖의 각도: 0.12 m(lidar_explore --mask-min-r 기본값)까지 봄(기존 --self-filter 0.22 대신). 위 표 값이 0.12보다 작으면 실제로는 0.12가 적용됨')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('capture')
    c.add_argument('--out', default='~/self_mask.json')
    c.add_argument('--topic', default='/scan')
    c.add_argument('--n', type=int, default=50)
    c.add_argument('--timeout', type=float, default=20.0)
    c.add_argument('--margin', type=float, default=0.02)
    c.add_argument('--min-hit', type=float, default=0.3, help='이 비율 이상 스캔에서 찍혀야 몸으로 봄')
    c.add_argument('--dilate', type=int, default=1, help='마스크를 양옆 빔 몇 개까지 넓힐지')
    c.add_argument('--arm', default='home', help='만들 때 팔 자세(기록용)')
    s = sub.add_parser('show')
    s.add_argument('file')
    k = sub.add_parser('check', help='같은 자리 새 스캔에 마스크 적용 → 헛 근접 비율')
    k.add_argument('file')
    k.add_argument('--topic', default='/scan')
    k.add_argument('--n', type=int, default=50)
    k.add_argument('--timeout', type=float, default=20.0)
    k.add_argument('--near', type=float, default=0.27, help='lidar_explore --near-stop')
    k.add_argument('--half-deg', type=float, default=90.0)
    k.add_argument('--front-offset-deg', type=float, default=0.0)
    k.add_argument('--min-r', type=float, default=0.12, help='lidar_explore --mask-min-r')
    q = sub.add_parser('compare', help='제자리 약 90° 돌려 만든 두 마스크 비교')
    q.add_argument('a')
    q.add_argument('b')
    q.add_argument('--tol', type=float, default=0.03)
    q.add_argument('--edge', type=int, default=1, help='구간 가장자리 빔 몇 개 차이까지 같은 것으로 볼지')
    a = ap.parse_args()
    if a.cmd == 'capture':
        capture(a)
    elif a.cmd == 'check':
        sm = SelfMask(a.file, a.min_r)
        _, msgs = get_scans(a.topic, a.n, a.timeout)
        frac, hits = near_check(sm, msgs, a.near, a.half_deg, a.front_offset_deg)
        print(f'스캔 {len(msgs)}장 중 ±{a.half_deg:.0f}° 3번째 최소 < {a.near:.2f} m: {len(hits)}장 ({frac * 100:.1f}%)')
        if hits:
            by = {}
            for r, d in hits:
                by.setdefault(round(d), []).append(r)
            for d, rs in sorted(by.items()):
                print(f'  {d:5d}°  {len(rs)}회  최소 {min(rs):.3f} m')
            print('불합격(0%여야 함): 위 각도의 마스크 가장자리를 확인 — capture --min-hit 0.1 또는 --dilate 2로 다시')
            sys.exit(1)
        print('합격(0%)')
    elif a.cmd == 'compare':
        same, odd = compare(a.a, a.b, a.tol, a.edge)
        print(f'양쪽 같은 구간(몸, 거리 차 ≤ {a.tol:.2f} m):')
        for s0, e0, va, vb in same:
            print(f'  {s0:7.1f}° ~ {e0:7.1f}°  {va:.3f} / {vb:.3f} m')
        if odd:
            print('한쪽에만 있거나 거리 차가 큰 구간(주변 물체가 마스크에 굳었을 수 있음):')
            for s0, e0, va, vb in odd:
                print(f'  {s0:7.1f}° ~ {e0:7.1f}°  a {va:.3f} / b {vb:.3f} m')
            print('불합격: 그 방향의 0.22~0.30 m 물체를 치우고 다시 capture')
            sys.exit(1)
        print('합격: 두 마스크가 같음')
    else:
        d = json.loads(Path(a.file).expanduser().read_text())
        print(f"{a.file}: {d.get('created')} 스캔 {d.get('scans')}장, 팔 {d.get('arm')}, frame {d.get('frame')}")
        show_rows(np.asarray(d['mask']), d['angle_min'], d['angle_increment'])


if __name__ == '__main__':
    main()
