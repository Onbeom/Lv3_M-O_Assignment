#!/usr/bin/env python3
"""원주 촬영 ROI 자동 찾기(순수 계산, ROS·로봇 명령 없음).

정지 상태 깊이 한 장에서 바닥 평면을 맞추고, 바닥보다 솟은 덩어리 중 물품 크기인 것을 찾는다.
정확히 1개일 때만 ROI를 돌려준다. 0개나 2개 이상이면 고르지 않고 이유와 후보를 돌려준다(사람이 정함).

바닥을 평면으로 맞추는 이유: 12-07 실물에서 TF로 잰 바닥이 z −.03(.3 m)~−.07(.9 m)로 기울어져 있어
고정 높이(z > .02)로는 낮은 물품의 아래쪽이 잘린다.

PC 확인: python3 orbit_auto_roi.py <촬영 폴더>   (저장된 depth/*.png·frames.jsonl·camera_info.json)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

import camera_scale as CS   # Lv3 CAMERA-640x360-01 C2: 640x480 pixel constants -> live camera_info

H_MIN, H_MAX = 0.018, 0.23        # 바닥 위 높이(m): 이보다 낮으면 바닥 잡음, 높으면 그리퍼·벽
TOP_MIN, TOP_MAX = 0.03, 0.20     # 덩어리 꼭대기 높이: 누운 초코에몽 .037 ~ 세운 포켓볼 .170
R_MIN, R_MAX = 0.35, 0.90         # base에서 거리 = orbit_simple 기본 허용 거리
WIDTH_MIN, WIDTH_MAX = 0.025, 0.24   # 덩어리 바닥 너비(m): 그리퍼 가장자리 깊이 잡음은 12-07 실물에서 ≤.023, 가장 얇은 물품 .037
STRIDE = 2
MIN_PX = 150                      # 솎은 화소 기준 최소 개수
TILT_MAX = math.radians(10)       # 맞춘 바닥이 odom 수평에서 이보다 기울면 거부
PAD = 8
MERGE_M = 0.05                    # 바닥 위치가 이만큼 안이면 한 물품의 조각(투명 병은 뚜껑·아래쪽만 따로 잡힘)
GRIP_BOX = (270, 245, 480, 480)   # 640x480 화소 기준(C2: grip_box(K)로 옮겨 씀)
GRIP_BOX_REF = GRIP_BOX   # 화면에서 그리퍼와 그 옆 깊이 잡음 자리(x0, y0, x1, y1). 카메라와 그리퍼가 함께 움직여 고정. 12-07 실물 잡음 중심이 모두 이 안


def fit_floor(P, rng, iters=200, tol=0.008):
    """P(N×3 odom 점)에서 수평에 가까운 가장 큰 평면 → (단위 법선, d, 안쪽 비율) 또는 None. n·p + d = 높이."""
    best, bn = None, 0
    S = P[rng.choice(len(P), min(len(P), 4000), replace=False)]
    for _ in range(iters):
        a, b, c = S[rng.choice(len(S), 3, replace=False)]
        n = np.cross(b - a, c - a)
        L = np.linalg.norm(n)
        if L < 1e-6:
            continue
        n = n / L * (1 if n[2] >= 0 else -1)
        if n[2] < math.cos(TILT_MAX):
            continue
        k = int((np.abs((S - a) @ n) < tol).sum())
        if k > bn:
            best, bn = (n, -float(n @ a)), k
    if best is None:
        return None
    q = S[np.abs(S @ best[0] + best[1]) < tol]
    c = q.mean(0)
    n = np.linalg.svd(q - c, full_matrices=False)[2][2]
    n = n * (1 if n[2] >= 0 else -1)
    return (n, -float(n @ c), bn / len(S)) if n[2] >= math.cos(TILT_MAX) else None


def label(mask):
    """4-이웃 연결 성분(합집합 찾기, scipy 없이) → 라벨 배열(0=배경)과 개수."""
    lab = np.zeros(mask.shape, np.int32)
    n = 0
    for y0, x0 in zip(*np.nonzero(mask)):
        if lab[y0, x0]:
            continue
        n += 1
        st = [(y0, x0)]
        lab[y0, x0] = n
        while st:
            y, x = st.pop()
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < mask.shape[0] and 0 <= xx < mask.shape[1] and mask[yy, xx] and not lab[yy, xx]:
                    lab[yy, xx] = n
                    st.append((yy, xx))
    return lab, n


def merge_parts(cands, parts):
    """같은 자리(MERGE_M 안)의 덩어리를 한 물품으로 합침. parts = 크기만 모자라 빠진 조각(합칠 때만 씀)."""
    out = []
    for c in sorted(cands, key=lambda c: -c['px']):
        near = [o for o in out if math.dist(o['xy'], c['xy']) < MERGE_M]
        out.append(dict(c)) if not near else _join(near[0], c)
    for c in parts:
        near = [o for o in out if math.dist(o['xy'], c['xy']) < MERGE_M]
        if near:
            _join(near[0], c)
    return out


def _join(o, c):
    """위치(xy)는 가장 큰 덩어리 것을 그대로 쓰고 화면 상자·높이·화소 수만 넓힘."""
    (x, y, w, h), (a, b, e, f) = o['roi'], c['roi']
    x0, y0 = min(x, a), min(y, b)
    o.update(roi=(x0, y0, max(x + w, a + e) - x0, max(y + h, b + f) - y0), px=o['px'] + c['px'],
             top=max(o['top'], c['top']), width=max(o['width'], c['width']), parts=o.get('parts', 1) + 1)


def grip_box(K, W, H):
    """그리퍼 잡음 자리(x0, y0, x1, y1)를 현재 camera_info 화면으로(640×480이면 GRIP_BOX 그대로)."""
    return CS.box(GRIP_BOX_REF, K, W, H)


def find_roi(depth_mm, K, T_cam_to_odom, base_xy, seed=0):
    """→ dict(ok, roi, reason, candidates, rejected, floor). roi = (x, y, w, h) 컬러 화소."""
    H, W = depth_mm.shape
    out = dict(ok=False, roi=None, candidates=[], rejected=[], floor=None)
    try:   # C2: camera_info가 없거나 크기와 K가 안 맞으면 거부(fail-closed)
        min_px, pad, floor_pts, gbox = (CS.count(MIN_PX, K, W, H), CS.length(PAD, K, W, H),
                                        CS.count(500, K, W, H), grip_box(K, W, H))
    except CS.CameraScaleError as e:
        return dict(out, reason=f'camera_info 거부: {e}')
    D = depth_mm[::STRIDE, ::STRIDE].astype(np.float64) / 1000.0
    vv, uu = np.mgrid[0:H:STRIDE, 0:W:STRIDE]
    ok = (D > 0.15) & (D < 1.5)
    if ok.mean() < 0.2:
        return dict(out, reason=f'깊이가 있는 화소가 {ok.mean() * 100:.0f}%뿐')
    T = np.asarray(T_cam_to_odom, float)
    pc = np.stack([(uu - K[2]) * D / K[0], (vv - K[5]) * D / K[4], D], -1)
    P = pc @ T[:3, :3].T + T[:3, 3]
    r = np.hypot(P[..., 0] - base_xy[0], P[..., 1] - base_xy[1])
    fl = fit_floor(P[ok & (r > 0.25) & (P[..., 2] < 0.10)], np.random.default_rng(seed)) \
        if (ok & (r > 0.25) & (P[..., 2] < 0.10)).sum() > floor_pts else None
    if fl is None or fl[2] < 0.5:
        return dict(out, reason='바닥 평면을 못 찾음')
    n, d, frac = fl
    out['floor'] = dict(tilt_deg=round(math.degrees(math.acos(min(1.0, n[2]))), 2), inlier=round(frac, 2))
    h = P @ n + d
    lab, cnt = label(ok & (h > H_MIN) & (h < H_MAX) & (r > 0.25))
    for k in range(1, cnt + 1):
        m = lab == k
        px = int(m.sum())
        if px < min_px:
            continue
        ys, xs = np.nonzero(m)
        x0, x1, y0, y1 = int(xs.min()) * STRIDE, int(xs.max()) * STRIDE, int(ys.min()) * STRIDE, int(ys.max()) * STRIDE
        q = P[m]
        wid = float(max(np.ptp(np.percentile(q[:, 0], [2, 98])), np.ptp(np.percentile(q[:, 1], [2, 98]))))
        top = float(np.percentile(h[m], 98))
        dist = float(np.median(r[m]))
        x, y = max(0, x0 - pad), max(0, y0 - pad)
        c = dict(roi=(x, y, min(W, x1 + pad) - x, min(H, y1 + pad) - y), px=px, top=round(top, 3),
                 width=round(wid, 3), dist=round(dist, 3),
                 xy=(float(np.median(q[:, 0])), float(np.median(q[:, 1]))), z=float(np.median(q[:, 2])))
        why = [w for bad, w in ((x0 <= 2 or y0 <= 2 or x1 >= W - 4 or y1 >= H - 4, '화면 가장자리에 걸림'),
                                (not TOP_MIN <= top <= TOP_MAX, '높이'), (not WIDTH_MIN <= wid <= WIDTH_MAX, '너비'),
                                (not R_MIN <= dist <= R_MAX, '거리'),
                                (gbox[0] <= (x0 + x1) / 2 <= gbox[2] and gbox[1] <= (y0 + y1) / 2 <= gbox[3], '그리퍼 자리')) if bad]
        out['rejected' if why else 'candidates'].append(dict(c, why=why) if why else c)
    C = out['candidates'] = merge_parts(out['candidates'], [c for c in out['rejected'] if set(c['why']) <= {'너비', '높이'}])
    if len(C) != 1:
        return dict(out, reason='물품 크기 덩어리 없음' if not C else f'물품 후보가 {len(C)}개 — 하나만 두거나 --roi로 지정')
    return dict(out, ok=True, roi=C[0]['roi'], reason='')


def combine(results, need=8, spread_m=0.02):
    """정지 상태 여러 장의 find_roi 결과 → (roi 또는 None, 설명). need장 이상이 한 개로 찾고 위치가 같아야 한다."""
    good = [r['roi'] for r in results if r['ok']]
    if len(good) < need:
        why = sorted({r['reason'] for r in results if not r['ok']})
        return None, f'{len(results)}장 중 {len(good)}장만 하나로 찾음({"; ".join(why)})'
    A = np.array(good, float)
    xy = np.array([r['candidates'][0]['xy'] for r in results if r['ok']], float)   # 조각이 나타났다 사라져도 바닥 위치는 그대로
    if np.max(np.abs(xy - np.median(xy, 0))) > spread_m:
        return None, '장마다 찾은 위치가 다름'
    x0, y0 = A[:, 0].min(), A[:, 1].min()
    x1, y1 = (A[:, 0] + A[:, 2]).max(), (A[:, 1] + A[:, 3]).max()
    return tuple(int(v) for v in (x0, y0, x1 - x0, y1 - y0)), f'{len(good)}/{len(results)}장'


def main(folder):
    from PIL import Image
    d = Path(folder)
    K = json.loads((d / 'camera_info.json').read_text())['k']
    R = [json.loads(s) for s in (d / 'frames.jsonl').read_text().splitlines()]
    bad, rois = [], []
    for r in R:
        D = np.array(Image.open(d / 'depth' / f"{r['i']:06d}.png"))
        f = find_roi(D, K, r['cam_to_odom'], r['odom'][:2])
        if not f['ok']:
            bad.append((r['i'], f['reason'], f['candidates'], f['rejected'][:3]))
        else:
            rois.append((r['i'], f['roi'], f['candidates'][0], f['floor']))
    print(f'{len(R)}장 중 하나로 찾음 {len(rois)}, 못 찾음 {len(bad)}')
    for b in bad[:8]:
        print('  못 찾음', b)
    for q in rois[::max(1, len(rois) // 6)]:
        print('  ', q)
    return rois


if __name__ == '__main__':
    main(sys.argv[1])
