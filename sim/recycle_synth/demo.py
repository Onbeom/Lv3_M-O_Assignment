"""분리수거 집기·놓기 시연 (Isaac Sim 6.1) — 합성 데이터의 장면 그대로 + 로봇 + 수거함 3개.

gen.py로 만든 폴더(예: ~/recycle_synth_data/v1)의 N번 장면을 같은 seed·메시로 다시 놓고, 로봇(waffle.usda)을
물리로 움직여 교사(규칙·IK, lessons/13-react/arm_ik.py)가 다음을 한다:
  물품 쪽으로 주행 → 정면 다가가기 → IK 집기(그리퍼 폭 안에 드는 높이·방향을 메시로 계산) → 들기
  → 맞는 수거함(캔·페트·종이)으로 주행 → 수거함 안에 놓기 → 성공 판정(물품이 맞는 수거함 안에 멈춤)

장면 차이(합성 사진과): 옆 벽·칸막이는 뺀다(직선 주행 교사라 길 찾기 없음, Nav2 몫). 뒤 벽·바닥·조명·받침대·물품·방해물은 그대로.
누운 물품, 그리퍼(열림 약 60 mm)에 안 들어가는 물품, 가는 길이 막힌 물품은 대상에서 뺀다.

실행:
  보기(외부 자유 시점, 무작위 3장면):
    ~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --random 3 --gui
  시연 저장(창 없이, 0~99번 장면):
    ~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --ids 0 100 --record ~/recycle_synth_data/demos_v1
저장 형식(learning/policy.py·vla_*.py와 같음): DIR/ok|fail/<장면번호>/episode.json, frames.jsonl, NNNNNNN.jpg(로봇 D435 640×480, 5 Hz)
  state/action = [전진 m/s, 회전 rad/s, joint1~4 rad, gripper_left m] (시뮬 관절값, 실물 offsets 없음)
  episode.json에 장면 번호·대상·결과·단계별 프레임 범위(phases)를 기록.
"""
import argparse
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]

ap = argparse.ArgumentParser()
ap.add_argument('--scenes', type=Path, required=True, help='gen.py로 만든 폴더(meta.json의 seed·메시 사용)')
ap.add_argument('--ids', type=int, nargs=2, default=[0, 10], metavar=('FROM', 'TO'))
ap.add_argument('--random', type=int, default=0, help='무작위로 고를 장면 수(주면 --ids 무시)')
ap.add_argument('--gui', action='store_true', help='Isaac 창(외부 자유 시점, 마우스로 회전·이동)')
ap.add_argument('--view', choices=['free', 'robot'], default='free')
ap.add_argument('--record', type=Path, help='시연 저장 폴더(ok/·fail/ 아래 장면별)')
ap.add_argument('--hold-end', type=float, default=2.0, help='--gui일 때 시연 끝나고 멈춰 보여 줄 초')
ap.add_argument('--max-s', type=float, default=120., help='시연 하나의 시뮬 시간 상한(초)')
ap.add_argument('--seed', type=int, default=0, help='--random 선택과 수거함 위치용')
ap.add_argument('--diag', action='store_true', help='바퀴·팔 구동 점검만')
ap.add_argument('--fps', type=int, default=30, help='화면·제어 갱신 Hz(물리는 120 Hz 고정, 낮출수록 빠름)')
ap.add_argument('--diag-grasp', default='', help='점검: 로봇 앞에 이 종류(can|pet|pack) 하나만 두고 집기')
ap.add_argument('--debug', action='store_true', help='집기·놓기 순간을 옆에서 찍은 사진(debug_*.jpg)을 저장 폴더에 남김')
A = ap.parse_args()
META = json.loads((A.scenes / 'meta.json').read_text())
sys.argv = ['gen.py', '--out', str(A.scenes), '--seed', str(META['seed']), '--meshes', META['meshes'], '--view', A.view] \
    + (['--gui'] if A.gui else [])
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / 'lessons/13-react'))
import gen as G  # noqa: E402  (SimulationApp·장면 슬롯·표본 함수)
import arm_ik  # noqa: E402

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402

app, stage = G.app, G.stage
URDF = REPO / 'simulation/waffle.urdf'
ROBOT_USD = REPO / 'simulation/waffle.usda'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
HOME = [0.0, -1.0, 0.7, 0.3]
OPEN, GRIP_OPEN, CLOSE = 0.010, 0.019, -0.010
WHEEL_R, WHEEL_SEP = 0.033, 0.288
LINK1 = np.array([-0.092, 0.0, 0.101])          # base_footprint → link1
FRONT = 0.125                                    # 로봇 앞끝(카메라 마운트 충돌 상자 0.121) base 중심에서 m
HALF_W = 0.15
GAP = 0.062                                      # 이 폭 이하 단면만 집기(패드 사이 최대 74 mm, 양쪽 6 mm 여유)
BIN_OF = {'can': 'can', 'pet': 'pet', 'pack': 'paper'}
NAME_KO = {'can': '캔', 'pet': '페트병', 'pack': '종이팩'}
BIN_KO = {'can': '캔', 'pet': '페트', 'paper': '종이'}
MASS = {'can': .011, 'pet': .015, 'pack': .010}
DT_REC = 0.2                                      # 5 Hz 기록


# ---------------------------------------------------------------- 장면에 물리 추가
for a in (G.ann_rgb, G.ann_depth, G.ann_inst):    # 고정 카메라(사진 생성용)는 끔
    a.detach()
# 충돌체는 물리가 장면을 읽을 때 메시 점으로 만들어지므로, 모든 자리에 미리 기본 모양을 넣어 둠(빈 메시는 충돌 없음)
for cls, slots in G.targets.items():
    for s in slots:
        s.set_points(G.LIB[cls]['points'][0], G.LIB[cls]['normals'][0])
for k, slots in G.distractors.items():
    for s in slots:
        s.set_points(G.M.distractor_shape(k, np.random.default_rng(0))[0])


def phys_material(path, sf, df):
    m = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(sf)
    api.CreateDynamicFrictionAttr(df)
    api.CreateRestitutionAttr(0.)
    return m


def bind_phys(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, 'physics')


scene = UsdPhysics.Scene.Define(stage, '/World/Physics')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
import os as _os
PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(int(_os.environ.get('DEMO_HZ', 120)))
ground = UsdGeom.Cube.Define(stage, '/World/Ground')
ground.CreateSizeAttr(1)
ground.AddTranslateOp().Set(Gf.Vec3d(2, 0, -0.05))
ground.AddScaleOp().Set(Gf.Vec3f(30, 30, 0.1))
UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
UsdGeom.Imageable(ground).MakeInvisible()
if _os.environ.get('DEMO_GROUND_MAT', '1') == '1':
    bind_phys(ground.GetPrim(), phys_material('/World/PhysMat/Floor', .8, .7))
for c, _, _ in G.walls:
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
obj_mat = phys_material('/World/PhysMat/Item', 1.0, .9)
RIGID = []


def collider_index(n):
    """보이는 메시(_rings: 고리 nz × 48점 + 위·아래 중심 2점)에서 충돌용 점 고르기 — 고리 최대 12개 × 12방향 + 중심 2.
    PhysX 볼록 껍질은 꼭짓점 제한(기본 64)에서 계산이 잘려 점 1,778개 캔은 위쪽이 빠졌음(높이 9 cm까지만 충돌)."""
    nz = (n - 2) // 48
    rings = np.unique(np.linspace(0, nz - 1, min(nz, 12)).round().astype(int))
    idx = [r * 48 + a for r in rings for a in range(0, 48, 4)] + [n - 2, n - 1]
    return np.array(idx)


def add_collider(s, mass, points):
    """슬롯에 숨긴 충돌 전용 메시를 달고 보이는 메시의 충돌은 끔. set_points가 충돌 메시도 같이 바꾸게."""
    p = s.x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p)
    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(mass)
    idx = collider_index(len(points))
    col = UsdGeom.Mesh.Define(stage, s.path + '/collider')
    col.CreateFaceVertexCountsAttr([3])
    col.CreateFaceVertexIndicesAttr([0, 1, 2])
    col.CreatePurposeAttr('guide')
    UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(col.GetPrim()).CreateApproximationAttr('convexHull')
    PhysxSchema.PhysxConvexHullCollisionAPI.Apply(col.GetPrim()).CreateHullVertexLimitAttr(255)
    bind_phys(col.GetPrim(), obj_mat)
    s.col, s.col_idx = col, idx
    orig = s.set_points

    def set_points(pts, normals=None, _orig=orig, _s=s):
        _orig(pts, normals)
        _s.col.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(np.asarray(pts)[_s.col_idx], np.float32)))
    s.set_points = set_points
    s.set_points(points)
    RIGID.append(s)


for cls, slots in G.targets.items():
    for s in slots:
        add_collider(s, MASS[cls], G.LIB[cls]['points'][0])
for k, slots in G.distractors.items():
    for s in slots:
        add_collider(s, 0.08, G.M.distractor_shape(k, np.random.default_rng(0))[0])

# 수거함 3개(원본 USD 참조)
BINS = {}
for b in ('can', 'pet', 'paper'):
    BINS[b] = G.RefSlot(f'/World/DemoBins/{b}', G.ASSETS / 'recycle_bin.usda', 'binType', b)


# ---------------------------------------------------------------- 로봇
def fixed_transform(frame):
    joints = {j.find('child').get('link'): j for j in ET.parse(URDF).findall('joint')}
    m = Gf.Matrix4d(1)
    while frame in joints:
        j = joints[frame]
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
        r, p, y = [math.degrees(float(v)) for v in o.get('rpy', '0 0 0').split()]
        t = Gf.Matrix4d(1)
        t.SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), r) * Gf.Rotation(Gf.Vec3d.YAxis(), p) * Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        t.SetTranslateOnly(Gf.Vec3d(*xyz))
        m *= t
        frame = j.find('parent').get('link')
    return m


robot = stage.DefinePrim('/World/Robot', 'Xform')
robot.GetReferences().AddReference(str(ROBOT_USD))
rprims = list(Usd.PrimRange(robot))
ROOT = next(p for p in rprims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
BASE = next(p for p in rprims if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() == 'base_footprint')
tire = phys_material('/World/PhysMat/Tire', 1., 1.)
PhysxSchema.PhysxMaterialAPI.Apply(tire.GetPrim()).CreateFrictionCombineModeAttr('max')
caster = phys_material('/World/PhysMat/Caster', 0., 0.)
PhysxSchema.PhysxMaterialAPI.Apply(caster.GetPrim()).CreateFrictionCombineModeAttr('min')
bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
for p in rprims:   # sim/scene.py와 같은 바퀴·캐스터 마찰
    if _os.environ.get('DEMO_NO_TIRE') == '1':
        break
    if not p.HasAPI(UsdPhysics.CollisionAPI):
        continue
    par = p.GetParent()
    if par.GetName().startswith('wheel_'):
        bind_phys(p, tire)
    elif par == BASE and bbox.ComputeWorldBound(p).ComputeAlignedRange().GetMin()[2] < .01:
        bind_phys(p, caster)
        lift = float(_os.environ.get('DEMO_CASTER_LIFT', .004))   # 캐스터를 살짝 올려 두 바퀴가 무게를 받게(네 점 접촉에서 한 바퀴가 뜨는 문제)
        for op in UsdGeom.Xformable(p).GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                v = op.Get()
                op.Set(type(v)(v[0], v[1], v[2] + lift))
rubber = phys_material('/World/PhysMat/FingerRubber', 1.4, 1.2)
for side, sign in (('left', 1), ('right', -1)):
    # URDF 손가락 충돌체는 손가락 메시 전체의 볼록 껍질(안쪽 면 y=-12 mm → 최대 열림 56 mm)이고 질량 1 g이라
    # 가벼운 물품을 뚫고 지나감. 그 충돌체는 끄고, 손가락 끝(palm STL x 35~65 mm)에 실제 크기 패드만 둠:
    # 안쪽 면 y=-3 mm → 열림 = 2·(0.018 + q) → q 0.019에서 74 mm, -0.010에서 16 mm (OpenMANIPULATOR-X 20~75 mm와 비슷)
    link = next(p for p in rprims if p.GetName() == f'gripper_{side}_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
    for ch in Usd.PrimRange(link):
        if ch != link and ch.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(ch).CreateCollisionEnabledAttr(False)
    UsdPhysics.MassAPI(link).CreateMassAttr(0.02)
    UsdPhysics.MassAPI(link).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    pad = UsdGeom.Cube.Define(stage, str(link.GetPath()) + '/FingerPad')
    pad.CreateSizeAttr(1.)
    pad.AddTranslateOp().Set(Gf.Vec3d(.05, sign * .0005, 0))
    pad.AddScaleOp().Set(Gf.Vec3f(.03, .007, .026))
    pad.CreateDisplayColorAttr([Gf.Vec3f(.12)])
    UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(pad.GetPrim()).Bind(rubber, UsdShade.Tokens.weakerThanDescendants, 'physics')
for j in rprims:
    if j.IsA(UsdPhysics.RevoluteJoint) and j.GetName() in JOINTS[:4]:
        d = UsdPhysics.DriveAPI.Apply(j, 'angular')
        d.CreateStiffnessAttr(1.75)      # 도 단위 계수
        d.CreateDampingAttr(.085)
    if j.GetName() in ('gripper_left_joint', 'gripper_right_joint') and j.IsA(UsdPhysics.PrismaticJoint):
        d = UsdPhysics.DriveAPI.Apply(j, 'linear')
        d.CreateStiffnessAttr(400.)
        d.CreateDampingAttr(10.)
        d.CreateMaxForceAttr(6.)        # 쥐는 힘 상한(손가락당 6 N)
# 로봇 카메라(D435 컬러) — sim/scene.py camera_reader와 같은 자세·내부값
rcam = UsdGeom.Camera.Define(stage, str(BASE.GetPath()) + '/sensor_color_demo')
flip = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), 180))
rcam.AddTransformOp().Set(flip * fixed_transform('camera_color_optical_frame'))
rcam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
rcam.CreateHorizontalApertureAttr(20.0)
rcam.CreateVerticalApertureAttr(15.0)
rcam.CreateFocalLengthAttr(14.3)
rp = rep.create.render_product(str(rcam.GetPath()), (640, 480))
ann = rep.AnnotatorRegistry.get_annotator('rgb')
ann.attach(rp)
if A.gui:
    if A.view == 'robot':
        from omni.kit.viewport.utility import get_active_viewport
        get_active_viewport().camera_path = str(rcam.GetPath())
    else:
        try:
            from isaacsim.core.rendering_manager import ViewportManager
            ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[-1.2, -1.6, 1.6], target=[0.5, 0.0, 0.05])
        except Exception as e:
            print('자유 시점 설정 실패(마우스로 직접 이동):', e, flush=True)
    print('보기: Alt+왼쪽 끌기 = 회전, Alt+가운데 = 이동, 휠 = 확대/축소', flush=True)
timeline = omni.timeline.get_timeline_interface()
timeline.set_target_framerate(A.fps)
timeline.set_time_codes_per_second(A.fps)
DBG = None
if A.debug:
    dcam = UsdGeom.Camera.Define(stage, '/World/DebugCam')
    dcam.CreateFocalLengthAttr(18.0)
    dcam.CreateHorizontalApertureAttr(20.0)
    dcam.CreateVerticalApertureAttr(15.0)
    dcam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
    DBG_OP = dcam.AddTransformOp()
    _drp = rep.create.render_product(str(dcam.GetPath()), (640, 480))
    DBG = rep.AnnotatorRegistry.get_annotator('rgb')
    DBG.attach(_drp)


def aim_debug(target, side_dir, top=False):
    """점검용 카메라를 target 옆(side_dir 쪽 0.45 m, 위 0.2 m) 또는 바로 위(top)에 두고 target을 보게."""
    if DBG is None:
        return
    if top:
        eye = np.asarray(target) + np.array([0, 0, .35])
        up = Gf.Vec3d(-side_dir[1], side_dir[0], 0)
    else:
        eye = np.asarray(target) + np.array([side_dir[0] * .45, side_dir[1] * .45, .2])
        up = Gf.Vec3d(0, 0, 1)
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*map(float, target)), up).GetInverse()
    DBG_OP.Set(m)


# ---------------------------------------------------------------- 기하
def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rect_hit(cx, cy, yaw, hx, hy, px, py, r):
    """중심·방향·반폭(hx, hy) 직사각형과 원(px, py, r)이 겹치나."""
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (px - cx) + s * (py - cy), -s * (px - cx) + c * (py - cy)
    dx, dy = max(abs(lx) - hx, 0), max(abs(ly) - hy, 0)
    return dx * dx + dy * dy < r * r


def robot_hits(base_xy, yaw, circles, margin=.02):
    """로봇 몸(뒤 -0.20 ~ 앞 +0.14, 좌우 ±0.15)이 원들과 겹치나."""
    cx = base_xy[0] + math.cos(yaw) * (FRONT - .20) / 2
    cy = base_xy[1] + math.sin(yaw) * (FRONT - .20) / 2
    return any(rect_hit(cx, cy, yaw, (FRONT + .20) / 2 + margin, HALF_W + margin, *c) for c in circles)


def segment_clear(p0, p1, circles, half=.17):
    p0, p1 = np.asarray(p0), np.asarray(p1)
    d = p1 - p0
    L = np.linalg.norm(d) + 1e-9
    for (x, y, r) in circles:
        t = np.clip(np.dot([x, y] - p0, d) / L ** 2, 0, 1)
        if np.linalg.norm(p0 + t * d - [x, y]) < r + half:
            return False
    return True


def to_link1(pw, base_xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(pw[:2]) - base_xy
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], pw[2]]) - LINK1


def grasp_plan(o, bearing):
    """메시 점으로 집을 높이·손가락 닫는 방향 계산 → dict(g 세계 집는 점, az 팔 방향, vertical 위에서 내려와도 되나)."""
    wp = o['_wp']
    zb, zt = wp[:, 2].min(), wp[:, 2].max()
    angs = np.radians(np.arange(0, 180, 3))
    dirs = np.stack([np.cos(angs), np.sin(angs)], 1)
    for z in np.arange(zt - .032, zb + .02, -.005):   # 패드(높이 24 mm)가 끝에 걸리지 않게 윗면 3 cm 아래부터
        sl = wp[np.abs(wp[:, 2] - z) < .007][:, :2]
        if len(sl) < 8:
            continue
        proj = sl @ dirs.T
        width = proj.max(0) - proj.min(0)
        ok = np.nonzero((width <= GAP) & (width <= width.min() + .004))[0]   # 가장 좁은 방향(±4 mm)만 — 상자는 면에 맞춰 집음
        if not len(ok):
            continue
        opts = sorted(((abs(wrap(az - bearing)), az, i) for i in ok
                       for az in (angs[i] + math.pi / 2, angs[i] - math.pi / 2)), key=lambda t: t[0])   # 팔 방향 ⟂ 닫는 방향
        _, az, i = opts[0]
        azs = [a for d, a, _ in opts if d < math.radians(75)][::3] or [az]
        ctr = sl.mean(0) + dirs[i] * ((proj[:, i].max() + proj[:, i].min()) / 2 - (sl.mean(0) @ dirs[i]))
        above = wp[wp[:, 2] > z][:, :2]
        w_above = float(np.ptp(above @ dirs[i])) if len(above) else 0.
        return dict(g=np.array([ctr[0], ctr[1], z]), az=float(az), azs=[float(a) for a in azs], width=float(width[i]), vertical=bool(w_above <= GAP + .006),
                    h_above_bottom=float(z - zb), top=float(zt), bottom=float(zb))
    return None


PHI = (1.45, -0.4, -0.05)   # 손목 각 탐색 범위(arm_ik 기본 0.2보다 수평 쪽까지) — 먼 받침대·높은 페트용


def ik(p):
    return arm_ik.ik(*p, phi_pref=PHI)


def reach_ok(gl, plan):
    pts = [gl, gl + [0, 0, .08]]
    if plan['vertical']:
        pts.append(gl + [0, 0, .06])
    else:
        pts.append(gl - [.07, 0, 0])
    return all(ik(p)[0] is not None for p in pts)


def choose_target(objs, rng, why=None):
    """집을 물품·다가갈 자세 고르기. 막힌 길·닿지 않는 높이·그리퍼보다 큰 것은 뺌. why(list)에 뺀 이유를 남김."""
    why = why if why is not None else []
    circles_all = []
    for o in objs:
        if o['kind'] == 'stand':
            circles_all.append((o['pos'][0], o['pos'][1], .145, id(o)))
        elif o['kind'] in ('target', 'distractor', 'obstacle', 'bin'):
            if o.get('placement') == 'stand':
                continue
            r = o.get('r_xy', .2 if o['kind'] in ('obstacle', 'bin') else .05)
            circles_all.append((o['pos'][0], o['pos'][1], r + .01, id(o)))
    cands = [o for o in objs if o['kind'] == 'target']
    rng.shuffle(cands)
    for o in cands:
        tag = f"{o['cls']}/{o['state']}/{o['placement']}"
        if o['lying']:
            why.append(f'{tag}: 누움')
            continue
        bearing = math.atan2(o['pos'][1], o['pos'][0])
        plan = grasp_plan(o, bearing)
        if plan is None:
            why.append(f'{tag}: 그리퍼 폭({GAP * 1000:.0f} mm) 안에 드는 단면 없음')
            continue
        own = {id(o), id(o.get('on'))}
        others = [(x, y, r) for x, y, r, k in circles_all if k not in own]
        stand = o.get('on')
        fails = {}
        found = None
        for az in plan['azs']:                       # 다가갈 방향 후보(정면에 가까운 순)
            dirv = np.array([math.cos(az), math.sin(az)])
            for L in np.arange(.30, .42, .01):       # link1에서 집는 점까지 거리(실물 approach_link1_x 0.32와 비슷하게)
                base = plan['g'][:2] - (L + LINK1[0]) * dirv   # link1 = base + LINK1[0]·dir
                if robot_hits(base, az, others):
                    fails['몸이 다른 물체와 겹침'] = 1
                    continue
                if stand is not None and robot_hits(base, az, [(stand['pos'][0], stand['pos'][1], .145)], margin=.01):
                    fails['몸이 받침대와 겹침'] = 1
                    continue
                gl = to_link1(plan['g'], base, az)
                if not reach_ok(gl, plan):
                    fails['IK 안 닿음'] = 1
                    continue
                pre = base - .30 * dirv
                if not segment_clear([0, 0], pre, others + ([(stand['pos'][0], stand['pos'][1], .145)] if stand else []), half=.15):
                    fails['가는 길 막힘'] = 1
                    continue
                if not segment_clear(pre, base, others, half=.15):
                    fails['마지막 직진 막힘'] = 1
                    continue
                found = (az, base, pre)
                break
            if found:
                break
        if found:
            plan = dict(plan, az=found[0])
            return o, plan, found[1], found[2]
        why.append(f"{tag}: " + ', '.join(list(fails)[:3]))
    return None


def place_bins(rng, objs):
    """수거함 3개를 로봇 뒤쪽 반원에 나란히(입구가 로봇 쪽). 물체와 안 겹치게."""
    circles = [(o['pos'][0], o['pos'][1], .2) for o in objs if 'pos' in o]
    for _ in range(50):
        th = rng.uniform(math.radians(100), math.radians(260))
        R = rng.uniform(.9, 1.3)
        c = np.array([R * math.cos(th), R * math.sin(th)])
        n = -c / np.linalg.norm(c)                  # 수거함 앞(입구) 방향 = 로봇 쪽
        t = np.array([-n[1], n[0]])
        order = list(rng.permutation(['can', 'pet', 'paper']))
        cs = {b: c + (i - 1) * .30 * t for i, b in enumerate(order)}
        if all(min([math.hypot(*(cs[b] - [x, y])) - r for x, y, r in circles] + [9]) > .2 for b in cs):
            yaw = math.atan2(n[1], n[0])           # 수거함 로컬 +x(앞턱) = n
            return {b: (cs[b], yaw) for b in cs}
    return None


# ---------------------------------------------------------------- 실행 도구
class Run:
    def __init__(self, rec_dir=None):
        self.body = Articulation(str(ROOT.GetPath()))
        self.arm_idx = self.body.get_dof_indices(JOINTS)
        self.right_idx = self.body.get_dof_indices(['gripper_right_joint'])
        self.wheel_idx = self.body.get_dof_indices(['wheel_left_joint', 'wheel_right_joint'])
        self.cmd = [0., 0., *HOME, OPEN]
        self.rec_dir = rec_dir
        self.frames = []
        self.phase = None
        self.phases = {}
        self.t_next = 0.
        self.t0 = timeline.get_current_time()
        # 차체는 운동학: 명령한 (v, w)를 적분해 매 걸음 자세를 놓음(PhysX 바퀴 접촉이 한쪽으로 기울어 미끄러지는 문제 회피).
        p, q = self.body.get_world_poses()
        p = p.numpy()[0].astype(float)
        self.bx, self.by, self.bz, self.byaw = p[0], p[1], 0.002, yaw_of(q.numpy()[0])   # 바퀴가 바닥에 살짝 뜨게(밀어내기 진동 방지)
        self.t_last = timeline.get_current_time()

    # 상태
    def pose(self):
        p, q = self.body.get_world_poses()
        p, q = p.numpy()[0], q.numpy()[0]
        return p[:2].astype(float), yaw_of(q)

    def joints(self):
        return self.body.get_dof_positions(dof_indices=self.arm_idx).numpy()[0].astype(float)

    def twist(self):
        lin, ang = self.body.get_velocities()
        _, yaw = self.pose()
        lin = lin.numpy()[0]
        return float(lin[0] * math.cos(yaw) + lin[1] * math.sin(yaw)), float(ang.numpy()[0][2])

    def now(self):
        return timeline.get_current_time() - self.t0

    def set_phase(self, name):
        self.phase = name
        self.phases.setdefault(name, [len(self.frames), len(self.frames)])

    # 한 걸음
    def step(self):
        v, w = self.cmd[0], self.cmd[1]
        wl, wr = (v - w * WHEEL_SEP / 2) / WHEEL_R, (v + w * WHEEL_SEP / 2) / WHEEL_R
        self.body.set_dof_velocity_targets([wl, wr], dof_indices=self.wheel_idx)   # 바퀴는 보기용으로 돌림
        self.body.set_dof_position_targets(self.cmd[2:7], dof_indices=self.arm_idx)
        self.body.set_dof_position_targets([self.cmd[6]], dof_indices=self.right_idx)
        # 차체는 운동학: 명령한 (v, w)를 적분해 자세를 놓음(PhysX 바퀴 접촉이 한쪽으로 기울어 미끄러지는 문제 회피).
        now = timeline.get_current_time()
        dt = max(0., now - self.t_last)
        self.t_last = now
        self.byaw = wrap(self.byaw + w * dt)
        self.bx += v * math.cos(self.byaw) * dt
        self.by += v * math.sin(self.byaw) * dt
        if v != 0 or w != 0 or not getattr(self, '_parked', False):   # 멈춰 있을 땐 순간이동 생략
            h = self.byaw / 2
            self.body.set_world_poses([[self.bx, self.by, self.bz]], [[math.cos(h), 0., 0., math.sin(h)]])
            self.body.set_velocities([[v * math.cos(self.byaw), v * math.sin(self.byaw), 0.]], [[0., 0., w]])
            self._parked = v == 0 and w == 0
        app.update()
        t = self.now()
        if t >= self.t_next:
            self.t_next = t + DT_REC
            if self.rec_dir is not None:
                self.record()
            if self.phase:
                self.phases[self.phase][1] = len(self.frames)
        if t > A.max_s:
            raise TimeoutError('시연 시간 초과')

    def record(self):
        px = np.asarray(ann.get_data())
        if px.ndim != 3 or px.shape[0] != 480:
            return
        name = f'{len(self.frames):07d}.jpg'
        Image.fromarray(px[:, :, :3]).save(self.rec_dir / name, quality=90)
        v, w = self.twist()
        j = self.joints()
        self.frames.append(dict(time=round(self.now(), 3), image=name, phase=self.phase,
                                state=[v, w, *map(float, j)], action=list(map(float, self.cmd))))

    def pads(self):
        self.tip()
        out = []
        for f in self._fingers:
            p, q = f.get_world_poses()
            w, x, y, z = q.numpy()[0]
            ax = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])
            out.append(p.numpy()[0] + .05 * ax)
        return out

    def tip(self):
        """두 손가락 패드 중심의 가운데(세계 좌표)."""
        if not hasattr(self, '_fingers'):
            self._fingers = [RigidPrim(str(next(p for p in rprims if p.GetName() == f'gripper_{s}_link'
                                                and p.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath())) for s in ('left', 'right')]
        out = []
        for f in self._fingers:
            p, q = f.get_world_poses()
            w, x, y, z = q.numpy()[0]
            ax = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])
            out.append(p.numpy()[0] + .05 * ax)
        return np.mean(out, 0)

    def snap(self, name):
        if DBG is None or self.rec_dir is None:
            return
        self._snapping = True
        for _ in range(4):   # 카메라를 옮긴 뒤 렌더가 따라오도록 몇 번 갱신(팔 목표는 그대로라 자세 유지)
            self.step()
        self._snapping = False
        px = np.asarray(DBG.get_data())
        if px.ndim == 3:
            Image.fromarray(px[:, :, :3]).save(self.rec_dir / f'debug_{name}.jpg', quality=85)

    def wait(self, s):
        end = self.now() + s
        while self.now() < end:
            self.step()

    # 바퀴
    def stop(self):
        self.cmd[0] = self.cmd[1] = 0.
        self.wait(.3)

    def turn_to(self, yaw_t, tol=.03):
        while True:
            _, yaw = self.pose()
            e = wrap(yaw_t - yaw)
            if abs(e) < tol:
                break
            self.cmd[0], self.cmd[1] = 0., float(np.sign(e) * np.clip(abs(e) * 1.5, .1, .6))
            self.step()
        self.stop()

    def drive_to(self, xy, tol=.02, vmax=.15):
        xy = np.asarray(xy, float)
        while True:
            p, yaw = self.pose()
            d = xy - p
            dist = np.linalg.norm(d)
            if dist < tol:
                break
            e = wrap(math.atan2(d[1], d[0]) - yaw)
            if abs(e) > .35:
                self.cmd[0], self.cmd[1] = 0., float(np.sign(e) * np.clip(abs(e) * 1.5, .1, .6))
            else:
                self.cmd[0] = float(np.clip(.8 * dist, .03, vmax))
                self.cmd[1] = float(np.clip(2.0 * e, -.6, .6))
            self.step()
        self.stop()

    def straight(self, dist, v=.08):
        p0, yaw = self.pose()
        while np.linalg.norm(self.pose()[0] - p0) < abs(dist) - .003:
            self.cmd[0], self.cmd[1] = float(np.sign(dist) * v), 0.
            self.step()
        self.stop()

    # 팔
    def arm_to(self, j, speed=1.2):
        j0 = np.array(self.cmd[2:6])
        j = np.asarray(j, float)
        T = max(.4, np.abs(j - j0).max() / speed)
        t0 = self.now()
        while (t := self.now() - t0) < T:
            self.cmd[2:6] = list(j0 + (j - j0) * min(1, t / T))
            self.step()
        self.cmd[2:6] = list(j)
        self.wait(.3)

    def line(self, p0, p1, phi, speed=.06):
        """link1 기준 직선 이동(매 걸음 IK, 손목 각 phi 고정 우선)."""
        p0, p1 = np.asarray(p0), np.asarray(p1)
        T = max(.4, np.linalg.norm(p1 - p0) / speed)
        t0 = self.now()
        while True:
            t = min(1, (self.now() - t0) / T)
            p = p0 + (p1 - p0) * t
            j = arm_ik.ik_phi(*p, phi) or ik(p)[0]
            if j is None:
                raise RuntimeError(f'IK 실패 {np.round(p, 3).tolist()}')
            self.cmd[2:6] = list(j)
            self.step()
            if t >= 1:
                break
        self.wait(.3)

    def grip(self, val, s=.8):
        self.cmd[6] = val
        self.wait(s)


_RP = {}
FINGER_L = None


def attach(slot):
    """들어 올리기까지 성공한 물품을 왼손가락에 고정 관절로 붙임(순간이동하는 차체로 옮길 때 미끄러져 떨어지지 않게)."""
    global FINGER_L
    if FINGER_L is None:
        FINGER_L = next(p for p in rprims if p.GetName() == 'gripper_left_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
    fp, fq = RigidPrim(str(FINGER_L.GetPath())).get_world_poses()
    fp, fq = fp.numpy()[0].astype(float), fq.numpy()[0].astype(float)
    op, oq = _RP[slot.path].get_world_poses()
    op, oq = op.numpy()[0].astype(float), oq.numpy()[0].astype(float)
    Tf = Gf.Matrix4d().SetRotate(Gf.Quatd(*fq)).SetTranslateOnly(Gf.Vec3d(*fp))
    To = Gf.Matrix4d().SetRotate(Gf.Quatd(*oq)).SetTranslateOnly(Gf.Vec3d(*op))
    rel = To * Tf.GetInverse()          # 물품 자세를 손가락 좌표로(USD 행 벡터 규약)
    j = UsdPhysics.FixedJoint.Define(stage, '/World/GraspJoint')
    j.CreateBody0Rel().SetTargets([FINGER_L.GetPath()])
    j.CreateBody1Rel().SetTargets([slot.x.GetPrim().GetPath()])
    j.CreateLocalPos0Attr(Gf.Vec3f(*rel.ExtractTranslation()))
    j.CreateLocalRot0Attr(Gf.Quatf(rel.ExtractRotationQuat()))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))


def detach():
    if stage.GetPrimAtPath('/World/GraspJoint').IsValid():
        stage.RemovePrim('/World/GraspJoint')


def item_pose(slot):
    if slot.path not in _RP:
        _RP[slot.path] = RigidPrim(slot.path)
    p, q = _RP[slot.path].get_world_poses()
    return p.numpy()[0].astype(float)


def park_unused(used_paths, n_walls=0):
    """안 쓰는 자리는 멀리 치우고 강체를 끔(숨긴 물체도 물리는 살아 있어서). 안 쓰는 벽(1 m 상자)도 치움."""
    for wi, (c, (t, r, sc), _) in enumerate(G.walls):
        if wi >= n_walls:
            t.Set(Gf.Vec3d(-100 - 3 * wi, -100, -5))
    k = 0
    groups = [G.stands, G.bins, [G.obstacle], list(BINS.values())] + list(G.targets.values()) + list(G.distractors.values())
    for grp in groups:
        for s in grp:
            prim = s.x.GetPrim()
            used = s.path in used_paths
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(used)
            if not used:
                s.t.Set(Gf.Vec3d(100 + 3 * k, 100, -5))
                k += 1
    ob = G.obstacle.inner
    if ob.HasAPI(UsdPhysics.RigidBodyAPI):
        UsdPhysics.RigidBodyAPI(ob).CreateRigidBodyEnabledAttr(G.obstacle.path in used_paths)


# ---------------------------------------------------------------- 시연 하나
def episode(i, rng):
    timeline.stop()
    detach()
    app.update()
    srng = np.random.default_rng([G.args.seed, i])          # gen.py와 같은 순서로 뽑아 같은 장면
    frame = G.sample_frame(srng)
    objs, fp = G.sample_objects(srng)
    walls = [w for w in G.sample_walls(srng, fp) if w['kind'] == 'back']
    _, _, slot_of = G.apply(frame, objs, walls, srng)
    why = []
    pick = choose_target(objs, rng, why)
    if pick is None:
        return dict(scene=i, result='skip', reason='집을 물품 없음: ' + ' | '.join(why))
    o, plan, base_goal, pre = pick
    bins = place_bins(rng, objs)
    if bins is None:
        return dict(scene=i, result='skip', reason='수거함 놓을 자리 없음')
    for b, (c, yaw) in bins.items():
        BINS[b].place([c[0], c[1], 0], G.quat_from_R(G.Rz(yaw)))
    park_unused(set(slot_of) | {b.path for b in BINS.values()}, len(walls))
    slot = G.targets[o['cls']][o['slot']]
    cls = o['cls']
    bin_name = BIN_OF[cls]
    instr = f'{NAME_KO[cls]}을 집어서 {BIN_KO[bin_name]} 수거함에 넣어' if cls != 'pet' else f'페트병을 집어서 페트 수거함에 넣어'
    rec = None
    if A.record:
        rec = A.record / 'pending' / f'{i:06d}'
        if rec.exists():
            import shutil
            shutil.rmtree(rec)
        rec.mkdir(parents=True)
    _RP.clear()
    timeline.play()
    for _ in range(5):
        app.update()
    R = Run(rec)
    R.body.set_dof_positions([*HOME, OPEN], dof_indices=R.arm_idx)
    R.body.set_dof_positions([OPEN], dof_indices=R.right_idx)
    R.wait(.6)
    start = item_pose(slot)
    info = dict(scene=i, target=dict(cls=cls, state=o['state'], crush_mode=o['crush_mode'], placement=o['placement'],
                                     color_shift=o['color_shift'], start=start.tolist()),
                grasp=dict(z_above_bottom=plan['h_above_bottom'], width=plan['width'], vertical=plan['vertical'],
                           az_deg=math.degrees(plan['az'])),
                bin=dict(name=bin_name, center=bins[bin_name][0].tolist(), yaw_deg=math.degrees(bins[bin_name][1])),
                instruction=instr)
    t_wall = time.time()
    try:
        # 1) 다가가기: 준비점 → 방향 맞춤 → 정면 직진
        R.set_phase('approach')
        R.drive_to(pre)
        R.turn_to(plan['az'])
        R.drive_to(base_goal, tol=.01, vmax=.08)
        R.turn_to(plan['az'], tol=.015)
        # 2) 집기: 실제 로봇 자세로 집는 점을 link1 좌표로
        R.set_phase('pick')
        bxy, yaw = R.pose()
        g = plan['g'].copy()
        g[:2] += item_pose(slot)[:2] - start[:2]            # 밀렸으면 따라감
        gl = to_link1(g, bxy, yaw)
        for nudge in (0, .02, -.02, .04):             # 실제 멈춘 자리에서 안 닿으면 앞뒤로 조금 옮겨 다시
            if nudge:
                R.straight(nudge, v=.04)
                bxy, yaw = R.pose()
                gl = to_link1(g, bxy, yaw)
            if reach_ok(gl, plan):
                break
        j, phi = ik(gl)
        if j is None:
            raise RuntimeError('집는 점 IK 실패')
        pre_g = gl + ([0, 0, .06] if plan['vertical'] else [-.07, 0, .01])
        aim_debug(g, (-math.sin(plan['az']), math.cos(plan['az'])))
        R.grip(GRIP_OPEN, .5)
        jp = arm_ik.ik_phi(*pre_g, phi) or ik(pre_g)[0]
        R.arm_to(jp)
        R.snap('1_pregrasp')
        R.line(pre_g, gl, phi)
        R.snap('2_grasp')
        aim_debug(g, (-math.sin(plan['az']), math.cos(plan['az'])), top=True)
        R.snap('2b_grasp_top')
        aim_debug(g, (-math.sin(plan['az']), math.cos(plan['az'])))
        info['tip_err_mm'] = np.round((R.tip() - g) * 1000, 1).tolist()   # 손끝 실제 - 목표(세계 xyz)
        info['g'] = np.round(g, 4).tolist()
        info['tip'] = np.round(R.tip(), 4).tolist()
        info['item_now'] = np.round(item_pose(slot), 4).tolist()
        info['base_now'] = [round(float(v), 4) for v in (*R.pose()[0], R.pose()[1])]
        R.grip(CLOSE, 1.0)
        R.snap('3_closed')
        lift = gl + [0, 0, .08]
        R.line(gl, lift, phi)
        R.snap('4_lift')
        z_now = item_pose(slot)[2]
        held = z_now - start[2] > .04
        info['picked'] = bool(held)
        if not held:
            raise RuntimeError(f'집기 실패(물품 {100 * (z_now - start[2]):.1f} cm 들림)')
        attach(slot)
        # 3) 옮기기: 들어 올린 채 팔을 몸 쪽으로, 후진 → 수거함 앞
        R.set_phase('carry')
        h = plan['h_above_bottom']
        carry_z = max(.06 + h - LINK1[2], lift[2])
        carry = np.array([.28, 0., min(carry_z, .20)])   # 몸 앞으로 내밀어 카메라 마운트와 안 닿게
        R.line(lift, carry, phi, speed=.08)
        R.straight(-.15)
        c, byaw = bins[bin_name]
        n = np.array([math.cos(byaw), math.sin(byaw)])
        drop_w = np.array([c[0], c[1], .003 + .03 + h])     # 물품 바닥이 수거함 바닥 3 cm 위에 오게
        D = None
        for Dc in np.arange(.235, .34, .01):                 # 앞턱(중심에서 0.098)과 로봇 앞끝이 안 닿는 거리부터
            dl_c = np.array([Dc - LINK1[0], 0., drop_w[2] - LINK1[2]])   # base→수거함 중심 Dc, link1은 base보다 0.092 뒤
            ab_c = np.array([dl_c[0], 0., max(dl_c[2], carry[2])])
            if ik(dl_c)[0] is not None and ik(ab_c)[0] is not None and ik(dl_c + [0, 0, .06])[0] is not None:
                D = Dc
                break
        if D is None:
            raise RuntimeError('수거함 위 IK 안 닿음')
        R.drive_to(c + (D + .35) * n)
        R.turn_to(byaw + math.pi)
        R.drive_to(c + D * n, tol=.01, vmax=.06)
        R.turn_to(byaw + math.pi, tol=.015)
        # 4) 놓기: 수거함 가운데 위로 → 내려서 바닥 3 cm 위에서 놓음 → 팔 빼기
        R.set_phase('place')
        bxy, yaw = R.pose()
        dl = to_link1(drop_w, bxy, yaw)
        above = np.array([dl[0], dl[1], max(dl[2], carry[2])])
        aim_debug(drop_w, (-math.sin(yaw), math.cos(yaw)))
        R.line(carry, above, phi, speed=.08)
        R.line(above, dl, phi)
        R.snap('5_place')
        detach()
        R.grip(GRIP_OPEN, 1.0)
        R.snap('6_released')
        R.line(dl, dl + [0, 0, .06], phi)
        R.arm_to(HOME)
        R.straight(-.15)
        R.set_phase('done')
        R.wait(1.0)
        info['result'] = 'ok'
    except Exception as e:
        import traceback
        info['result'] = 'fail'
        info['reason'] = str(e)
        if not isinstance(e, (RuntimeError, TimeoutError)):
            info['trace'] = traceback.format_exc()[-600:]
        R.cmd[0] = R.cmd[1] = 0.
        try:
            R.wait(.5)
        except Exception:
            pass
    # 판정: 물품이 맞는 수거함 안(로컬 |x|<0.095, |y|<0.12)에 멈췄나
    pz = item_pose(slot)
    in_bin = None
    for b, (c, yaw) in bins.items():
        cc, ss = math.cos(yaw), math.sin(yaw)
        lx, ly = cc * (pz[0] - c[0]) + ss * (pz[1] - c[1]), -ss * (pz[0] - c[0]) + cc * (pz[1] - c[1])
        if abs(lx) < .095 and abs(ly) < .12 and pz[2] < .16:
            in_bin = b
    info['final'] = pz.tolist()
    info['in_bin'] = in_bin
    if info['result'] == 'ok' and in_bin != bin_name:
        info['result'] = 'fail'
        info['reason'] = f'수거함 판정 실패(들어간 곳: {in_bin})'
    info['sim_s'] = round(R.now(), 1)
    info['wall_s'] = round(time.time() - t_wall, 1)
    info['frames'] = len(R.frames)
    info['phases'] = R.phases
    if A.gui and A.hold_end > 0:
        R.wait(A.hold_end)
    if rec is not None:
        names = ['linear_m_s', 'yaw_rad_s', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
        (rec / 'episode.json').write_text(json.dumps(dict(
            schema='waffle-twist-joint-position-v1', instruction=instr, state=names, action=names,
            source='sim/recycle_synth/demo.py IK teacher (Isaac Sim 6.1)', offsets=None,
            **{k: v for k, v in info.items() if k != 'instruction'}),
            ensure_ascii=False, indent=1))
        (rec / 'frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in R.frames))
        dest = A.record / ('ok' if info['result'] == 'ok' else 'fail') / rec.name
        if dest.exists():
            import shutil
            shutil.rmtree(dest)
        dest.parent.mkdir(parents=True, exist_ok=True)
        rec.rename(dest)
    return info


def main():
    rows = (A.scenes / 'labels.jsonl').read_text().splitlines()
    rng = np.random.default_rng(A.seed)
    ids = (sorted(rng.choice(len(rows), min(A.random, len(rows)), replace=False).tolist()) if A.random
           else list(range(A.ids[0], min(A.ids[1], len(rows)))))
    print('장면:', ids, flush=True)
    if A.record:
        A.record.mkdir(parents=True, exist_ok=True)
    log = (A.record / 'results.jsonl').open('a') if A.record else None
    stats = {}
    for i in ids:
        info = episode(i, np.random.default_rng([A.seed, i]))
        stats[info['result']] = stats.get(info['result'], 0) + 1
        tgt = info.get('target', {})
        print(f"장면 {i:06d}: {info['result']} {tgt.get('cls', '')}({tgt.get('state', '')}, {tgt.get('placement', '')}) "
              f"{info.get('reason', '')} 시뮬 {info.get('sim_s', 0)} s, 실제 {info.get('wall_s', 0)} s", flush=True)
        if log:
            log.write(json.dumps(info, ensure_ascii=False) + '\n')
            log.flush()
        if not app.is_running():
            break
    print('합계', stats, flush=True)


def diag():
    timeline.stop(); app.update()
    srng = np.random.default_rng([G.args.seed, 0])
    frame = G.sample_frame(srng); objs, fp = G.sample_objects(srng)
    if _os.environ.get('DIAG_EMPTY') == '1':
        objs = []
    _, _, slot_of = G.apply(frame, objs, [], srng)
    park_unused(set(slot_of), 0)
    for b in BINS.values():
        print('bin', b.path, b.t.Get(), flush=True)
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.CollisionAPI) and not str(p.GetPath()).startswith('/World/Robot'):
            wb = bbox.ComputeWorldBound(p).ComputeAlignedRange()
            mn, mx = wb.GetMin(), wb.GetMax()
            if mn[0] < .5 and mx[0] > -.4 and mn[1] < .4 and mx[1] > -.4 and mn[2] < .2:
                print('near robot:', p.GetPath(), [round(v, 3) for v in mn], [round(v, 3) for v in mx], flush=True)
    timeline.play()
    for _ in range(5):
        app.update()
    R = Run(None)
    print('dof names', R.body.dof_names, flush=True)
    print('wheel idx', R.wheel_idx.numpy() if hasattr(R.wheel_idx, 'numpy') else R.wheel_idx, flush=True)
    for p in rprims:
        if p.HasAPI(UsdPhysics.CollisionAPI) and ('wheel' in str(p.GetPath()) or 'caster' in str(p.GetPath()).lower() or p.GetParent() == BASE):
            wb = bbox.ComputeWorldBound(p).ComputeAlignedRange()
            print('col', p.GetPath(), p.GetTypeName(), [round(v, 3) for v in wb.GetMin()], [round(v, 3) for v in wb.GetMax()], flush=True)
    p, q = R.body.get_world_poses()
    print('start z', p.numpy()[0].round(4).tolist(), flush=True)
    for wl, wr in ((3, 0), (0, 3), (3, 3), (-3, 3)):
        p0, y0 = R.pose()
        for k in range(60):
            R.body.set_dof_velocity_targets([wl, wr], dof_indices=R.wheel_idx)
            R.body.set_dof_position_targets(R.cmd[2:7], dof_indices=R.arm_idx)
            app.update()
        p1, y1 = R.pose()
        dv = R.body.get_dof_velocities().numpy()[0]
        d = p1 - p0
        fwd = d[0] * math.cos(y0) + d[1] * math.sin(y0)
        q = R.body.get_world_poses()[1].numpy()[0]
        w_, x_, y_, z_ = q
        roll = math.degrees(math.atan2(2 * (w_ * x_ + y_ * z_), 1 - 2 * (x_ * x_ + y_ * y_)))
        pitch = math.degrees(math.asin(max(-1, min(1, 2 * (w_ * y_ - z_ * x_)))))
        print('roll', round(roll, 2), 'pitch', round(pitch, 2), end=' ')
        print('wheel cmd', wl, wr, 'fwd', round(float(fwd), 3), 'dyaw', round(wrap(y1 - y0), 3), 'wheels', np.round(dv[:2], 2).tolist(), 'z', round(float(R.body.get_world_poses()[0].numpy()[0][2]), 4), flush=True)
    R.cmd[2:6] = [0.3, 0.2, 0.3, 0.5]
    R.wait(2)
    print('arm', R.joints().round(3).tolist(), flush=True)


def diag_grasp(cls):
    timeline.stop(); app.update()
    o = dict(kind='target', cls=cls, slot=0, variant=0, state='intact', crush_mode='intact', lying=False,
             size_scale=[1, 1, 1], dh_mm=0, dw_mm=0, yaw=0.3, roll=0., color_shift=False, r_xy=.04, seed=1,
             pos=[0.30 + LINK1[0], 0.0, 0.0], placement='floor')
    _, _, slot_of = G.apply(dict(cam=dict(pitch_deg=0, roll_deg=0, dz=0), floor=G.sample_frame(np.random.default_rng(0))['floor'],
                                 light=G.sample_frame(np.random.default_rng(0))['light']), [o], [], np.random.default_rng(0))
    park_unused(set(slot_of), 0)
    slot = G.targets[cls][0]
    if _os.environ.get('DIAG_STATIC') == '1':   # 캔 대신 고정 상자(물리 강체 아님)를 같은 자리에
        slot.t.Set(Gf.Vec3d(5, 5, 0))
        sb = UsdGeom.Cube.Define(stage, '/World/DiagBox')
        sb.CreateSizeAttr(1.)
        sb.AddTranslateOp().Set(Gf.Vec3d(o['pos'][0], 0, .067))
        sb.AddScaleOp().Set(Gf.Vec3f(.05, .05, .134))
        UsdPhysics.CollisionAPI.Apply(sb.GetPrim())
    _RP.clear()
    rec = Path('/tmp/claude-1000/-home-pa4-waffle-mpx-lyrical/6313ad49-c2bd-4971-bc4e-89ba8bb1bedb/scratchpad/diag_grasp')
    rec.mkdir(parents=True, exist_ok=True)
    timeline.play()
    for _ in range(5):
        app.update()
    R = Run(rec)
    R.body.set_dof_positions([*HOME, OPEN], dof_indices=R.arm_idx)
    R.wait(.5)
    start = item_pose(slot)
    from omni.physx import get_physx_scene_query_interface
    hits = []
    def _cb(h):
        hits.append(h.rigid_body + ' | ' + h.collision)
        return True
    for z in (.01, .05, .10, .13):
        hits.clear()
        get_physx_scene_query_interface().overlap_sphere(.01, Gf.Vec3d(o['pos'][0], 0, z), _cb, False)
        print('overlap z', z, hits, flush=True)
        hits.clear()
        get_physx_scene_query_interface().overlap_sphere(.01, Gf.Vec3d(o['pos'][0], .022, z), _cb, False)
        print('overlap edge z', z, hits, flush=True)
    plan = grasp_plan(o, 0.)
    print('plan', {k: v for k, v in plan.items() if k != 'azs'}, 'start', start.round(4).tolist(), flush=True)
    g = plan['g']
    bxy, yaw = R.pose()
    gl = to_link1(g, bxy, yaw)
    j, phi = ik(gl)
    print('gl', gl.round(3).tolist(), 'phi', phi, flush=True)
    aim_debug(g, (0., 1.), top=True)
    R.grip(GRIP_OPEN, .5)
    pre = gl + [0, 0, .06]
    R.arm_to(arm_ik.ik_phi(*pre, phi) or ik(pre)[0])
    R.line(pre, gl, phi)
    R.snap('a_open_top')
    print('tip', R.tip().round(4).tolist(), 'g', g.round(4).tolist(), flush=True)
    for p in Usd.PrimRange(stage.GetPrimAtPath(str(ROOT.GetPath()).rsplit('/', 1)[0]) if False else robot):
        if p.GetName() in ('FingerPad',) or 'gripper' in p.GetName():
            print('  prim', p.GetPath(), p.GetTypeName(), 'col', p.HasAPI(UsdPhysics.CollisionAPI),
                  UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() if p.HasAPI(UsdPhysics.CollisionAPI) else None,
                  'inst', p.IsInstanceProxy(), p.IsInstance(), flush=True)
    for m in slot.parts.values():
        pr = m.GetPrim()
        print('  item', pr.GetPath(), pr.HasAPI(UsdPhysics.CollisionAPI), pr.HasAPI(UsdPhysics.MeshCollisionAPI),
              UsdPhysics.MeshCollisionAPI(pr).GetApproximationAttr().Get(), len(m.GetPointsAttr().Get() or []), flush=True)
    for k in range(6):
        R.cmd[6] = GRIP_OPEN - (GRIP_OPEN - CLOSE) * (k + 1) / 6
        R.wait(.3)
        pl, pr = R.pads()
        print('  grip cmd', round(R.cmd[6], 4), 'q', round(float(R.joints()[4]), 4), 'item', item_pose(slot).round(4).tolist(),
              'pad L', pl.round(4).tolist(), 'pad R', pr.round(4).tolist(), 'gap', round(float(np.linalg.norm(pl - pr)), 4), flush=True)
    R.snap('b_closed_top')
    if _os.environ.get('DIAG_FLOOR') == '1':   # 패드가 바닥과도 안 닿는지: 열린 손을 바닥 아래로 밀어 봄
        R.grip(GRIP_OPEN, .5)
        p_side = gl + [0., .09, 0.]
        R.line(gl, p_side, phi)
        R.line(p_side, p_side - [0, 0, .12], phi)
        print('floor test tip z', round(float(R.tip()[2]), 4), 'target z', round(float(p_side[2] - .12 + LINK1[2]), 4), flush=True)
    R.line(gl, gl + [0, 0, .08], phi)
    print('after lift item', item_pose(slot).round(4).tolist(), 'q', round(float(R.joints()[4]), 4), flush=True)


try:
    if A.diag_grasp:
        diag_grasp(A.diag_grasp)
    else:
        diag() if A.diag else main()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
