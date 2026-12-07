"""분리수거 물품 3종(캔·페트·종이팩)과 방해물의 메시 — 멀쩡함 + 찌그러짐 변형 (numpy만 사용).

치수·색은 ref/project3_isaac_assets/usd/props/*.usda와 같게 만든다(원본은 고치지 않음).
  캔   Ø53 × 134 mm, 알루미늄
  페트 몸통 Ø65 × 210 mm, 병목 Ø28, 파란 뚜껑, 투명
  팩   55 × 55 × 95 mm, 흰 종이 + 초록 띠(z 50~70 mm)

같은 종류의 변형은 모두 같은 위상(점 개수·면 구성)이라, 생성기는 점 좌표만 바꿔 끼운다.
메시 라이브러리(npz + 확인용 usda)는 `python meshes.py OUT_DIR`로 만든다(원점 = 바닥 가운데, 단위 m).
"""
import json
import sys
from pathlib import Path

import numpy as np

NTH = 48  # 둘레 분할

CLASSES = ('can', 'pet', 'pack')
NOMINAL = {'can': dict(d=0.053, h=0.134), 'pet': dict(d=0.065, h=0.210), 'pack': dict(d=0.055, h=0.095)}


# ---------------------------------------------------------------- 기본 형상
def _rings(profile_r, profile_z, nth=NTH, square=False):
    """회전체(또는 정사각 단면) 격자: 점 [nz*nth + 2], 사각면, 각 점의 (u=z/H, θ)."""
    th = np.linspace(0, 2 * np.pi, nth, endpoint=False)
    if square:   # 정사각 둘레를 nth점으로(각 변 nth/4점, 모서리 포함) — 반지름 r은 반변 길이
        k = nth // 4
        t = np.linspace(-1, 1, k, endpoint=False)
        sq = np.concatenate([np.stack([np.ones(k), t], 1), np.stack([-t, np.ones(k)], 1),
                             np.stack([-np.ones(k), -t], 1), np.stack([t, -np.ones(k)], 1)])
        ring = sq
    else:
        ring = np.stack([np.cos(th), np.sin(th)], 1)
    pts = []
    for r, z in zip(profile_r, profile_z):
        pts.append(np.column_stack([ring * r, np.full(len(ring), z)]))
    pts = np.concatenate(pts)
    nz = len(profile_r)
    pts = np.vstack([pts, [0, 0, profile_z[0]], [0, 0, profile_z[-1]]])
    faces = []
    for i in range(nz - 1):
        for j in range(nth):
            a, b = i * nth + j, i * nth + (j + 1) % nth
            faces.append([a, b, b + nth, a + nth])
    bot, top = nz * nth, nz * nth + 1
    tris = []
    for j in range(nth):
        tris.append([bot, (j + 1) % nth, j])
        tris.append([top, (nz - 1) * nth + j, (nz - 1) * nth + (j + 1) % nth])
    return pts, faces, tris


def _pack_faces(quads, tris):
    counts = [4] * len(quads) + [3] * len(tris)
    idx = [i for f in quads for i in f] + [i for f in tris for i in f]
    return np.array(counts, np.int32), np.array(idx, np.int32)


def _dense(z_knots, r_knots, n):
    """프로파일 꺾임점 사이를 촘촘히(변형이 매끄럽게 보이도록)."""
    z = []
    r = []
    for i in range(len(z_knots) - 1):
        seg = max(1, int(round(n * (z_knots[i + 1] - z_knots[i]) / (z_knots[-1] - z_knots[0]))))
        zz = np.linspace(z_knots[i], z_knots[i + 1], seg, endpoint=False)
        z.extend(zz)
        r.extend(np.interp(zz, z_knots, r_knots))
    z.append(z_knots[-1])
    r.append(r_knots[-1])
    return np.array(r), np.array(z)


def base_shape(cls):
    """→ dict(points, counts, indices, parts{name: face mask}, u, th) 원본 형상."""
    if cls == 'can':
        r, z = _dense([0, .004, .126, .131, .134], [.0235, .0265, .0265, .024, .024], 36)
        square = False
    elif cls == 'pet':
        r, z = _dense([0, .006, .14, .16, .175, .192, .1921, .21], [.03, .0325, .0325, .022, .014, .014, .0152, .0152], 48)
        square = False
    elif cls == 'pack':
        r, z = _dense([0, .095], [.0275, .0275], 24)
        square = True
    else:
        raise ValueError(cls)
    pts, quads, tris = _rings(r, z, square=square)
    counts, idx = _pack_faces(quads, tris)
    nz = len(r)
    H = z[-1]
    # 면별 원래 높이(부품 나누기)
    fz = np.array([pts[f, 2].mean() for f in quads] + [pts[f, 2].mean() for f in tris])
    parts = {}
    if cls == 'pet':
        parts = {'body': fz < .1918, 'cap': fz >= .1918}
    elif cls == 'pack':
        parts = {'body': ~((fz > .05) & (fz < .07)), 'band': (fz > .05) & (fz < .07)}
    else:
        parts = {'body': np.ones(len(fz), bool)}
    u = pts[:, 2] / H
    th = np.arctan2(pts[:, 1], pts[:, 0])
    return dict(points=pts.astype(np.float64), counts=counts, indices=idx, parts=parts, u=u, th=th, H=H, nz=nz)


# ---------------------------------------------------------------- 변형
def _settle(p):
    """바닥에 닿게: 최저점 z=0, 바닥 중심을 xy 원점으로."""
    p = p.copy()
    p[:, 2] -= p[:, 2].min()
    lo = p[p[:, 2] < p[:, 2].min() + 0.01]
    p[:, :2] -= lo[:, :2].mean(0)
    return p


def _dents(p, base, rng, n, depth, width, wmask=None):
    """표면 안쪽으로 가우시안 눌림 n개."""
    rxy = np.linalg.norm(p[:, :2], axis=1) + 1e-9
    for _ in range(n):
        th0 = rng.uniform(-np.pi, np.pi)
        u0 = rng.uniform(.15, .85)
        dth = np.angle(np.exp(1j * (base['th'] - th0)))
        g = np.exp(-(dth / width) ** 2 - ((base['u'] - u0) / (width * .8)) ** 2)
        if wmask is not None:
            g = g * wmask
        d = rng.uniform(*depth) * g
        p[:, 0] -= d * p[:, 0] / rxy
        p[:, 1] -= d * p[:, 1] / rxy
    return p


def crush(cls, base, rng):
    """찌그러진 변형 하나 → (점, 설명 dict). 위상은 base와 같음."""
    p = base['points'].copy()
    u, th, H = base['u'], base['th'], base['H']
    mode = None
    if cls == 'can':
        mode = rng.choice(['axial', 'squeeze', 'dent'])
        if mode == 'axial':          # 위에서 밟아 납작: 높이 45~80 %, 둘레에 주름
            s = rng.uniform(.45, .8)
            k = rng.integers(3, 7)
            amp = rng.uniform(.06, .18)
            phase = rng.uniform(0, 2 * np.pi)
            fold = 1 + amp * np.sin(k * th + phase + 3 * u) * np.sin(np.pi * np.clip(u, 0, 1) * rng.integers(1, 3))
            p[:, :2] *= fold[:, None]
            p[:, 2] *= s
            tilt = rng.uniform(-.25, .25)          # 윗면 기울어짐
            p[:, 2] += tilt * p[:, 0] * u
        elif mode == 'squeeze':      # 옆에서 쥐어 가운데가 납작(모래시계)
            u0, w = rng.uniform(.35, .65), rng.uniform(.18, .35)
            sq = rng.uniform(.35, .7)
            g = np.exp(-((u - u0) / w) ** 2)
            p[:, 0] *= 1 - (1 - sq) * g
            p[:, 1] *= 1 + .25 * (1 - sq) * g
            p[:, 2] *= rng.uniform(.9, 1.0)
        else:                        # 눌린 자국 여러 개
            p = _dents(p, base, rng, rng.integers(2, 5), (.004, .011), .5)
    elif cls == 'pet':
        mode = rng.choice(['flatten', 'wrinkle', 'dent'])
        body = np.clip((0.70 - u) / 0.15, 0, 1)   # 몸통만(병목·뚜껑은 그대로)
        if mode == 'flatten':        # 납작하게 밟음
            f = rng.uniform(.3, .65)
            p[:, 0] *= 1 - (1 - f) * body
            p[:, 1] *= 1 + .35 * (1 - f) * body
            p[:, 2] *= rng.uniform(.85, 1.0)
        elif mode == 'wrinkle':      # 구겨짐: 높이 줄고 비틀림 + 불규칙 주름
            s = rng.uniform(.65, .92)
            twist = rng.uniform(-1.0, 1.0)
            noise = np.zeros(len(p))
            for _ in range(5):
                k, m = rng.integers(2, 7), rng.integers(1, 5)
                noise += rng.uniform(.02, .07) * np.sin(k * th + rng.uniform(0, 6.3)) * np.sin(m * np.pi * u + rng.uniform(0, 6.3))
            p[:, :2] *= (1 + noise * body)[:, None]
            a = twist * u * body
            c, sn = np.cos(a), np.sin(a)
            p[:, 0], p[:, 1] = c * p[:, 0] - sn * p[:, 1], sn * p[:, 0] + c * p[:, 1]
            zb = np.minimum(u, .70) * H
            p[:, 2] = np.where(u < .70, zb * s, p[:, 2] - .70 * H * (1 - s))
        else:
            p = _dents(p, base, rng, rng.integers(2, 6), (.005, .014), .45, wmask=body)
    elif cls == 'pack':
        mode = rng.choice(['flatten', 'fold_top', 'crumple'])
        if mode == 'flatten':        # 한쪽으로 눌러 납작(폭은 넓어짐)
            f = rng.uniform(.3, .6)
            mid = np.sin(np.pi * np.clip(u, 0, 1)) ** .5
            p[:, 0] *= 1 - (1 - f) * mid
            p[:, 1] *= 1 + .3 * (1 - f) * mid
        elif mode == 'fold_top':     # 윗부분을 한쪽으로 접음
            z0 = rng.uniform(.55, .8) * H
            ang = rng.uniform(.5, 1.4) * rng.choice([-1, 1])
            hinge_x = .0275 * np.sign(ang)
            sel = p[:, 2] > z0
            x, z = p[sel, 0] - hinge_x, p[sel, 2] - z0
            c, s = np.cos(ang), np.sin(ang)
            p[sel, 0] = c * x + s * z + hinge_x
            p[sel, 2] = -s * x + c * z + z0
            p[sel, 0] += np.sign(ang) * .002
        else:                        # 구김: 높이 70~90 % + 불규칙 눌림
            p[:, 2] *= rng.uniform(.7, .9)
            p = _dents(p, base, rng, rng.integers(3, 6), (.004, .012), .55)
            p[:, :2] *= (1 + .05 * np.sin(4 * th + rng.uniform(0, 6))[:, None])
    p = _settle(p)
    ext = p.max(0) - p.min(0)
    return p, dict(mode=str(mode), height_m=float(ext[2]), width_m=float(max(ext[0], ext[1])),
                   depth_m=float(min(ext[0], ext[1])))


def vertex_normals(points, counts, indices):
    n = np.zeros_like(points)
    k = 0
    for c in counts:
        f = indices[k:k + c]
        k += c
        a, b, d = points[f[0]], points[f[1]], points[f[2]]
        fn = np.cross(b - a, d - a)
        n[f] += fn
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    return n


# ---------------------------------------------------------------- 방해물(비슷한 색·모양, 치수는 물품과 일부러 다르게)
DISTRACTORS = ('cup', 'mug', 'tall_cyl', 'short_cyl', 'box', 'glass_bottle')


def distractor_shape(kind, rng):
    """→ (points, counts, indices, dims dict). 매번 새 치수."""
    if kind == 'cup':            # 종이컵: 아래 좁고 위 넓은 원뿔대
        h, rb, rt = rng.uniform(.075, .12), rng.uniform(.022, .028), rng.uniform(.033, .042)
        r, z = _dense([0, h], [rb, rt], 16)
    elif kind == 'mug':          # 머그: 넓고 낮은 원통(손잡이 생략)
        h, rr = rng.uniform(.08, .105), rng.uniform(.038, .045)
        r, z = _dense([0, h], [rr, rr], 16)
    elif kind == 'tall_cyl':     # 보온병·스프레이: 캔보다 길고 페트보다 길거나 가늘다
        h = rng.choice([rng.uniform(.16, .185), rng.uniform(.24, .28)])
        rr = rng.uniform(.021, .03)
        r, z = _dense([0, h * .93, h], [rr, rr, rr * .7], 24)
    elif kind == 'short_cyl':    # 참치캔·작은 통: 캔보다 낮다
        h, rr = rng.uniform(.04, .095), rng.uniform(.03, .045)
        r, z = _dense([0, h], [rr, rr], 12)
    elif kind == 'glass_bottle': # 유리병: 페트와 비슷한 윤곽, 색 유리, 키 다름
        h = rng.choice([rng.uniform(.15, .185), rng.uniform(.235, .29)])
        rr = rng.uniform(.026, .034)
        r, z = _dense([0, h * .6, h * .78, h], [rr, rr, .013, .012], 30)
    elif kind == 'box':          # 작은 상자: 팩과 비슷하지만 한 변 이상이 15 mm 넘게 다름
        while True:
            a, b, c = rng.uniform(.035, .09), rng.uniform(.035, .09), rng.uniform(.05, .16)
            if max(abs(a - .055), abs(b - .055), abs(c - .095)) > .015:
                break
        r, z = _dense([0, c], [.5, .5], 8)
        pts, quads, tris = _rings(r, z, square=True)
        pts[:, 0] *= a
        pts[:, 1] *= b
        counts, idx = _pack_faces(quads, tris)
        return pts, counts, idx, dict(height_m=float(c), width_m=float(max(a, b)), depth_m=float(min(a, b)))
    else:
        raise ValueError(kind)
    pts, quads, tris = _rings(r, z)
    counts, idx = _pack_faces(quads, tris)
    ext = pts.max(0) - pts.min(0)
    return pts, counts, idx, dict(height_m=float(ext[2]), width_m=float(ext[0]), depth_m=float(ext[1]))


# ---------------------------------------------------------------- 라이브러리
def fit_spec(p, rng, spec):
    """찌그러진 점들을 기준 범위 안의 높이·너비로 맞춤. spec = {'height_mm': [lo, hi], 'width_mm': [lo, hi]}.
    너비 = 바닥에 세웠을 때 가로 최대 폭(위에서 본 외곽의 긴 변). 목표값을 범위 안에서 고르게 뽑아 축별로 늘이거나 줄인다."""
    ext = p.max(0) - p.min(0)
    if spec.get('height_mm'):
        th = rng.uniform(*spec['height_mm']) / 1000
        p[:, 2] *= th / ext[2]
    if spec.get('width_mm'):
        tw = rng.uniform(*spec['width_mm']) / 1000
        p[:, :2] *= tw / max(ext[0], ext[1])
    return _settle(p)


def build_library(out, n_crushed=40, seed=0, spec=None):
    """spec(선택): {종류: {'height_mm': [lo, hi], 'width_mm': [lo, hi]}} — 발제의 찌그러짐 허용 범위."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    index = {}
    for cls in CLASSES:
        base = base_shape(cls)
        P = [_settle(base['points'])]
        info = [dict(mode='intact', height_m=float(np.ptp(base['points'][:, 2])),
                     width_m=float(np.ptp(base['points'][:, 0])), depth_m=float(np.ptp(base['points'][:, 1])))]
        cs = (spec or {}).get(cls)
        for _ in range(n_crushed):
            p, d = crush(cls, base, rng)
            if cs:
                p = fit_spec(p, rng, cs)
                ext = p.max(0) - p.min(0)
                d.update(height_m=float(ext[2]), width_m=float(max(ext[0], ext[1])), depth_m=float(min(ext[0], ext[1])))
            P.append(p)
            info.append(d)
        P = np.stack(P).astype(np.float32)
        np.savez_compressed(out / f'{cls}.npz', points=P, counts=base['counts'], indices=base['indices'],
                            **{f'part_{k}': v for k, v in base['parts'].items()})
        index[cls] = info
        for i in (0, 1, 2, 3):
            write_usda(out / f'{cls}_{i:02d}.usda', P[i], base['counts'], base['indices'])
    (out / 'index.json').write_text(json.dumps(index, indent=1))
    (out / 'spec.json').write_text(json.dumps(spec, indent=1))
    return index


def write_usda(path, points, counts, indices):
    """확인용(Isaac/usdview에서 열기) — 생성기는 npz를 씀."""
    pts = ', '.join(f'({x:.5f}, {y:.5f}, {z:.5f})' for x, y, z in points)
    path.write_text(f'''#usda 1.0
(
    defaultPrim = "Obj"
    metersPerUnit = 1
    upAxis = "Z"
)
def Mesh "Obj"
{{
    int[] faceVertexCounts = {list(map(int, counts))}
    int[] faceVertexIndices = {list(map(int, indices))}
    point3f[] points = [{pts}]
    uniform token subdivisionScheme = "none"
}}
''')


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path, nargs='?', default=Path.home() / 'recycle_synth_data/meshes')
    ap.add_argument('--spec', type=Path, help='찌그러짐 허용 범위 JSON(crush_spec.json 형식)')
    ap.add_argument('--n', type=int, default=40, help='종류별 찌그러짐 변형 수')
    a = ap.parse_args()
    spec = json.loads(a.spec.read_text()) if a.spec else None
    if spec:
        spec = {k: v for k, v in spec.items() if k in CLASSES and v}
    idx = build_library(a.out, a.n, spec=spec)
    for cls, info in idx.items():
        modes = {}
        for d in info[1:]:
            modes[d['mode']] = modes.get(d['mode'], 0) + 1
        h = [d['height_m'] * 1000 for d in info[1:]]
        w = [d['width_m'] * 1000 for d in info[1:]]
        print(f'{cls}: intact h={info[0]["height_m"]*1000:.0f} mm, crushed {len(info)-1} {modes}, '
              f'h {min(h):.0f}~{max(h):.0f} mm, w {min(w):.0f}~{max(w):.0f} mm')
    print('saved', a.out)
