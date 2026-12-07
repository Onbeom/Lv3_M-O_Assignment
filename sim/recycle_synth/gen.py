"""분리수거 물품 합성 데이터 생성기 (Isaac Sim 6.1, 로봇 D435 컬러 카메라 시점).

물리 없이 장면을 매 장 무작위로 다시 놓고 렌더만 한다(로봇 몸체는 그리지 않음 — 카메라 앞만 보이므로).
카메라: simulation/waffle.urdf의 camera_color_optical_frame = base_footprint 기준 (0.1168, 0.0325, 0.0875) m,
        수평(기울기 0), 640×480, fx = fy = 14.3 mm × 640 / 20 mm = 457.6 px, cx 320, cy 240 (sim/scene.py와 같음).

바꾸는 조건(장마다 무작위, 라벨에 기록):
  물품 멀쩡함/찌그러짐(meshes.py 라이브러리), 크기 ±(높이 20, 폭 10 mm), 받침대(70 mm)/바닥, 서 있음/누움,
  물품 색 바뀜, 방해물(비슷한 색·모양 6종), 개수·위치·방향, 바닥 색·질감, 조명, 벽·칸막이 배치, 수거함·장애물.

실행:
  ~/isaacsim6_venv/bin/python sim/recycle_synth/gen.py --out ~/recycle_synth_data/v1 --n 4000
  (이어서 만들기: 같은 명령 다시 — labels.jsonl의 마지막 번호 다음부터. --preview는 몇 장만 확인)

출력:
  OUT/frames/NNNNNN_rgb.jpg   컬러(JPEG 92)
  OUT/frames/NNNNNN_depth.png 깊이 mm(uint16, 0 = 값 없음), distance_to_image_plane
  OUT/frames/NNNNNN_mask.png  물체 번호(uint8, 0 = 배경·벽·바닥, k = objects[k-1])
  OUT/labels.jsonl            장마다 한 줄(형식은 README.md)
  OUT/meta.json               카메라 K, 생성 설정
"""
import argparse
import colorsys
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
ASSETS = REPO / 'ref/project3_isaac_assets/usd/props'

ap = argparse.ArgumentParser()
ap.add_argument('--out', type=Path, help='저장 폴더(--replay 때는 필요 없음)')
ap.add_argument('--replay', type=Path, help='이미 만든 폴더의 장면을 저장 없이 창에 다시 띄움(--gui 자동)')
ap.add_argument('--ids', type=int, nargs=2, default=[0, 20], metavar=('FROM', 'TO'), help='--replay로 볼 장 번호 범위 [FROM, TO)')
ap.add_argument('--random', type=int, default=0, help='--replay에서 무작위로 고를 장 수(주면 --ids 무시)')
ap.add_argument('--n', type=int, default=4000, help='총 장 수(이미 있으면 이어서)')
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--meshes', type=Path, default=Path.home() / 'recycle_synth_data/meshes')
ap.add_argument('--subframes', type=int, default=4)
ap.add_argument('--warmup', type=int, default=30)
ap.add_argument('--gui', action='store_true', help='Isaac 창을 띄움(로봇 카메라 시점으로 장면을 봄)')
ap.add_argument('--hold', type=float, default=0., help='--gui일 때 장면 하나를 몇 초 보여 줄지(예: 5). 그동안 마우스로 시점 이동 가능')
ap.add_argument('--view', choices=['free', 'robot'], default='free', help='--gui 창 시점: free = 외부 자유 시점(마우스로 회전·이동), robot = 로봇 카메라')
args = ap.parse_args()
if args.replay:   # 그 폴더를 만들 때의 seed·메시로 같은 장면을 다시 만든다(장면 = [seed, 장 번호]로 결정됨)
    _meta = json.loads((args.replay / 'meta.json').read_text())
    args.seed, args.meshes, args.gui = _meta['seed'], Path(_meta['meshes']), True
    args.hold = args.hold or 5.
elif args.out is None:
    ap.error('--out 이 필요합니다')

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': not args.gui, 'width': 640, 'height': 480})
import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
import cv2  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt  # noqa: E402

sys.path.insert(0, str(HERE))
import meshes as M  # noqa: E402

W, H = 640, 480
FX = FY = 14.3 * W / 20.0
CX, CY = W / 2, H / 2
CAM = np.array([0.1061547 + 0.0106, 0.0175 + 0.015, 0.010 + 0.065 + 0.0125])  # base_footprint 기준
STAND_H = 0.070
TAG_IDS = ('21', '22', '23')
BIN_TYPES = ('can', 'pet', 'paper')

settings = carb.settings.get_settings()
settings.set('/rtx/translucency/enabled', True)
settings.set('/rtx/post/dlss/execMode', 2)   # quality
settings.set('/rtx/post/aa/op', 2)


# ---------------------------------------------------------------- 무늬(바닥 질감) 이미지
def make_textures(folder):
    folder.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(123)
    out = {}
    s = 512
    yy, xx = np.mgrid[0:s, 0:s] / s

    def save(name, img):
        p = folder / f'{name}.png'
        if not p.exists():
            Image.fromarray(np.clip(img * 255, 0, 255).astype(np.uint8)).save(p)
        out[name] = p
    # 나무 마루
    plank = (np.floor(yy * 4) % 2)
    grain = 0.5 + 0.5 * np.sin(xx * 60 + 4 * np.sin(yy * 25) + plank * 3)
    base = np.array([.55, .38, .22])
    save('wood', base * (0.75 + 0.2 * grain[..., None] + 0.08 * plank[..., None]) * (1 - 0.6 * ((yy * 4) % 1 < .01)[..., None]))
    # 바둑판 타일
    chk = ((np.floor(xx * 4) + np.floor(yy * 4)) % 2)[..., None]
    save('checker', chk * np.array([.85, .85, .82]) + (1 - chk) * np.array([.35, .37, .4]))
    # 줄눈 있는 타일
    grout = (((xx * 4) % 1 < .03) | ((yy * 4) % 1 < .03))[..., None]
    save('tile', np.where(grout, .3, .78) * np.array([1, .98, .95]) + rng.normal(0, .02, (s, s, 1)))
    # 콘크리트(얼룩)
    n = cv2.GaussianBlur(rng.normal(0, 1, (s, s)).astype(np.float32), (0, 0), 6)
    n2 = rng.normal(0, 1, (s, s))
    save('concrete', (0.55 + 0.06 * n / n.std() + 0.03 * n2)[..., None] * np.ones(3))
    # 카펫(잔 무늬)
    save('carpet', (0.35 + 0.08 * rng.normal(0, 1, (s, s, 1))) * np.array([.45, .5, .75]))
    # 고무 매트(점)
    dots = ((((xx * 16) % 1 - .5) ** 2 + (((yy * 16) % 1 - .5) ** 2)) < .06)[..., None]
    save('rubber', np.where(dots, .28, .2) * np.ones(3))
    # 대리석
    m = cv2.GaussianBlur(rng.normal(0, 1, (s, s)).astype(np.float32), (0, 0), 20)
    vein = np.abs(np.sin(xx * 10 + yy * 4 + 6 * m / m.std()))
    save('marble', (0.92 - 0.25 * (vein < .08))[..., None] * np.array([1, .99, .97]))
    return out


# ---------------------------------------------------------------- USD 도우미
stage_ctx = omni.usd.get_context()
stage_ctx.new_stage()
stage = stage_ctx.get_stage()
UsdGeom.SetStageMetersPerUnit(stage, 1)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
world = UsdGeom.Xform.Define(stage, '/World')
stage.SetDefaultPrim(world.GetPrim())


def preview_mat(path, color=(.5, .5, .5), metallic=0., rough=.5, opacity=1.):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + '/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    ins = dict(diffuseColor=sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f),
               metallic=sh.CreateInput('metallic', Sdf.ValueTypeNames.Float),
               roughness=sh.CreateInput('roughness', Sdf.ValueTypeNames.Float),
               opacity=sh.CreateInput('opacity', Sdf.ValueTypeNames.Float))
    ins['diffuseColor'].Set(Gf.Vec3f(*color))
    ins['metallic'].Set(metallic)
    ins['roughness'].Set(rough)
    ins['opacity'].Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat, ins


def glass_mat(path):
    omni.kit.commands.execute('CreateMdlMaterialPrim', mtl_url='OmniGlass.mdl', mtl_name='OmniGlass', mtl_path=path)
    sh = UsdShade.Shader(stage.GetPrimAtPath(path + '/Shader'))
    ins = dict(glass_color=sh.CreateInput('glass_color', Sdf.ValueTypeNames.Color3f),
               frosting_roughness=sh.CreateInput('frosting_roughness', Sdf.ValueTypeNames.Float),
               glass_ior=sh.CreateInput('glass_ior', Sdf.ValueTypeNames.Float),
               thin_walled=sh.CreateInput('thin_walled', Sdf.ValueTypeNames.Bool))
    ins['glass_ior'].Set(1.45)
    ins['thin_walled'].Set(True)
    return UsdShade.Material(stage.GetPrimAtPath(path)), ins


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


class Slot:
    """한 물체 자리: Xform(이동·회전·크기) + 부품 메시들. 안 쓰면 숨김."""

    def __init__(self, path):
        self.path = path
        self.x = UsdGeom.Xform.Define(stage, path)
        self.t = self.x.AddTranslateOp()
        self.r = self.x.AddOrientOp()
        self.s = self.x.AddScaleOp()
        self.parts = {}
        self.hide()

    def mesh(self, name, counts, indices, mat):
        m = UsdGeom.Mesh.Define(stage, f'{self.path}/{name}')
        m.CreateFaceVertexCountsAttr(Vt.IntArray(list(map(int, counts))))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray(list(map(int, indices))))
        m.CreateSubdivisionSchemeAttr('none')
        m.CreateDoubleSidedAttr(True)
        bind(m.GetPrim(), mat)
        self.parts[name] = m
        return m

    def set_points(self, pts, normals=None):
        v = Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(pts, np.float32))
        for m in self.parts.values():
            m.GetPointsAttr().Set(v)
            if normals is not None:
                m.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(normals, np.float32)))
                m.SetNormalsInterpolation('vertex')

    def place(self, pos, quat_wxyz, scale=(1, 1, 1)):
        self.t.Set(Gf.Vec3d(*map(float, pos)))
        self.r.Set(Gf.Quatf(*map(float, quat_wxyz)))
        self.s.Set(Gf.Vec3f(*map(float, scale)))
        UsdGeom.Imageable(self.x.GetPrim()).MakeVisible()

    def hide(self):
        UsdGeom.Imageable(self.x.GetPrim()).MakeInvisible()


class RefSlot(Slot):
    def __init__(self, path, asset, vset, value):
        super().__init__(path)
        self.inner = stage.DefinePrim(path + '/Ref', 'Xform')
        self.inner.GetReferences().AddReference(str(asset))
        self.vset = self.inner.GetVariantSets().GetVariantSet(vset) if vset else None
        if self.vset:
            self.vset.SetVariantSelection(value)


# ---------------------------------------------------------------- 수학
def quat_from_R(R):
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = .25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, .25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, .25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, .25 * s
    return (w, x, y, z)


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def hsv(h, s, v):
    return colorsys.hsv_to_rgb(h % 1, s, v)


# ---------------------------------------------------------------- 장면 만들기
TEX = make_textures((args.out or args.replay).parent / 'textures')
LIB = {}
LIB_INFO = json.loads((args.meshes / 'index.json').read_text())
_spec_p = args.meshes / 'spec.json'
CRUSH_SPEC = (json.loads(_spec_p.read_text()) if _spec_p.exists() else None) or {}  # 발제 찌그러짐 범위(meshes.py --spec)
for cls in M.CLASSES:
    z = np.load(args.meshes / f'{cls}.npz')
    parts = {k[5:]: z[k] for k in z.files if k.startswith('part_')}
    LIB[cls] = dict(points=z['points'], counts=z['counts'], indices=z['indices'], parts=parts,
                    normals=[M.vertex_normals(p.astype(np.float64), z['counts'], z['indices']) for p in z['points']])


def split_faces(counts, indices, mask):
    off = np.concatenate([[0], np.cumsum(counts)])
    c = counts[mask]
    idx = np.concatenate([indices[off[i]:off[i + 1]] for i in np.nonzero(mask)[0]])
    return c, idx


# 바닥: 텍스처 바닥 여러 장 + 단색 1장, 매 장 하나만 보임
FLOOR_SIZE = 16.0
floors = {}
for name in list(TEX) + ['solid']:
    path = f'/World/Floor_{name}'
    mesh = UsdGeom.Mesh.Define(stage, path)
    h = FLOOR_SIZE / 2
    mesh.CreatePointsAttr([(-h + 2, -h, 0), (h + 2, -h, 0), (h + 2, h, 0), (-h + 2, h, 0)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    mat, ins = preview_mat(path + '_Mat', (.55, .55, .55), 0, .8)
    if name != 'solid':
        sh = UsdShade.Shader.Get(stage, path + '_Mat/Surface')
        rd = UsdShade.Shader.Define(stage, path + '_Mat/St')
        rd.CreateIdAttr('UsdPrimvarReader_float2')
        rd.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tx = UsdShade.Shader.Define(stage, path + '_Mat/Tex')
        tx.CreateIdAttr('UsdUVTexture')
        tx.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(TEX[name]))
        tx.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), 'result')
        tx.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
        tx.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
        ins['tint'] = tx.CreateInput('scale', Sdf.ValueTypeNames.Float4)
        ins['diffuseColor'].ConnectToSource(tx.ConnectableAPI(), 'rgb')
    bind(mesh.GetPrim(), mat)
    floors[name] = (mesh, st, ins)

# 조명
dome = UsdLux.DomeLight.Define(stage, '/World/Dome')
sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
sun_rot = UsdGeom.Xformable(sun).AddOrientOp()
bulb = UsdLux.SphereLight.Define(stage, '/World/Bulb')
bulb.CreateRadiusAttr(.08)
bulb_t = UsdGeom.Xformable(bulb).AddTranslateOp()

# 벽·칸막이(두께 30 mm, 높이 380 mm 기본)
walls = []
for i in range(7):
    c = UsdGeom.Cube.Define(stage, f'/World/Walls/W{i}')
    c.CreateSizeAttr(1)
    xf = UsdGeom.Xformable(c)
    ops = (xf.AddTranslateOp(), xf.AddOrientOp(), xf.AddScaleOp())
    mat, ins = preview_mat(f'/World/Walls/W{i}_Mat', (.85, .85, .82), 0, .6)
    bind(c.GetPrim(), mat)
    walls.append((c, ops, ins))

# 받침대·수거함·장애물(원본 USD 참조, 수정 안 함)
stands = [RefSlot(f'/World/Stands/S{i}', ASSETS / 'item_stand.usda', 'tagId', '21') for i in range(3)]
bins = [RefSlot('/World/Bins/B0', ASSETS / 'recycle_bin.usda', 'binType', 'can')]
obstacle = RefSlot('/World/Obstacle', ASSETS / 'obstacle_box.usda', None, None)

# 물품 자리: 종류마다 3개
targets = {cls: [] for cls in M.CLASSES}
for cls in M.CLASSES:
    L = LIB[cls]
    for i in range(3):
        s = Slot(f'/World/T/{cls}{i}')
        mats = {}
        for part, mask in L['parts'].items():
            if cls == 'pet' and part == 'body':
                mat, ins = glass_mat(f'/World/T/{cls}{i}_body_Mat')
            else:
                mat, ins = preview_mat(f'/World/T/{cls}{i}_{part}_Mat')
            c, idx = split_faces(L['counts'], L['indices'], mask)
            s.mesh(part, c, idx, mat)
            mats[part] = ins
        s.mats = mats
        targets[cls].append(s)

# 방해물 자리: 종류마다 2개
distractors = {k: [] for k in M.DISTRACTORS}
for k in M.DISTRACTORS:
    for i in range(2):
        s = Slot(f'/World/D/{k}{i}')
        if k == 'glass_bottle':
            mat, ins = glass_mat(f'/World/D/{k}{i}_Mat')
        else:
            mat, ins = preview_mat(f'/World/D/{k}{i}_Mat')
        pts, c, idx, _ = M.distractor_shape(k, np.random.default_rng(0))
        s.mesh('body', c, idx, mat)
        s.mats = {'body': ins}
        distractors[k].append(s)

# 카메라
cam = UsdGeom.Camera.Define(stage, '/World/Cam')
cam.CreateHorizontalApertureAttr(20.0)
cam.CreateVerticalApertureAttr(15.0)
cam.CreateFocalLengthAttr(14.3)
cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 50.0))
cam_op = cam.AddTransformOp()
rp = rep.create.render_product(str(cam.GetPath()), (W, H))
ann_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
ann_depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
ann_inst = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation_fast')
for a in (ann_rgb, ann_depth, ann_inst):
    a.attach(rp)


def cam_pose(pitch_deg, roll_deg, dz):
    """USD 카메라(-Z 바라봄, +Y 위) 세계 행렬과 광학 좌표(ROS: x 오른쪽, y 아래, z 앞) 변환."""
    eye = CAM + np.array([0, 0, dz])
    # 광학 축(세계): 앞 = +X, 오른쪽 = -Y, 아래 = -Z, 여기에 작은 pitch/roll
    Rw = Ry(math.radians(pitch_deg)) @ Rx(math.radians(roll_deg))
    fwd, right, down = Rw @ np.array([1., 0, 0]), Rw @ np.array([0, -1., 0]), Rw @ np.array([0, 0, -1.])
    R_opt = np.stack([right, down, fwd], 1)          # 열 = 광학 x,y,z 축의 세계 방향
    # USD 카메라: 로컬 +X = 오른쪽, +Y = 위(-down), -Z = 앞
    Rusd = np.stack([right, -down, -fwd], 1)
    m = Gf.Matrix4d(1)
    m.SetRotateOnly(Gf.Matrix3d(*Rusd.T.flatten().tolist()))
    m.SetTranslateOnly(Gf.Vec3d(*eye))
    return m, eye, R_opt


# ---------------------------------------------------------------- 표본 뽑기
TARGET_COLOR = {'can': (.75, .77, .8), 'pet': (.7, .85, .95), 'pack': (.96, .96, .93)}


def sample_frame(rng):
    f = {}
    f['cam'] = dict(pitch_deg=float(rng.normal(0, .8)), roll_deg=float(rng.normal(0, .5)), dz=float(rng.normal(0, .002)))
    floor = rng.choice(list(TEX) + ['solid'] * 2)
    if floor == 'solid':
        col = hsv(rng.random(), rng.uniform(0, .5), rng.uniform(.15, .9))
    else:
        g = rng.uniform(.6, 1.15)
        col = tuple(np.clip(g * (1 + rng.normal(0, .08, 3)), .2, 1.3))
    f['floor'] = dict(kind=str(floor), color=[float(c) for c in col], tile_m=float(rng.uniform(.4, 1.6)),
                      rough=float(rng.uniform(.35, .95)), off=[float(rng.random()), float(rng.random())])
    f['light'] = dict(dome=float(np.exp(rng.uniform(np.log(120), np.log(1500)))),
                      dome_color=[float(c) for c in hsv(rng.uniform(.05, .6), rng.uniform(0, .25), 1)],
                      sun=float(rng.uniform(300, 3500)) if rng.random() < .75 else 0.,
                      sun_elev=float(rng.uniform(20, 80)), sun_az=float(rng.uniform(0, 360)),
                      bulb=float(np.exp(rng.uniform(np.log(1.5e4), np.log(1.2e5)))) if rng.random() < .35 else 0.,
                      bulb_pos=[float(rng.uniform(-.5, 2.5)), float(rng.uniform(-1.5, 1.5)), float(rng.uniform(1.2, 2.5))])
    return f


def in_view(x, y, margin_deg=3):
    d = x - CAM[0]
    if d < .25:
        return False
    return abs(math.degrees(math.atan2(y - CAM[1], d))) < 35 - margin_deg


def sample_objects(rng):
    """→ 목록: 받침대, 물품, 방해물, 수거함, 장애물 (세계 좌표·자세·변형)."""
    footprints = []   # (x, y, r)

    def free(x, y, r, ignore=None):
        return all(math.hypot(x - a, y - b) > r + c for i, (a, b, c) in enumerate(footprints) if i != ignore)

    def floor_spot(r, dmin=.3, dmax=1.4, ang=32):
        for _ in range(60):
            d = dmin + (dmax - dmin) * rng.beta(1.3, 2.0)   # 가까운 쪽(40~90 cm)에 많이
            a = math.radians(rng.uniform(-ang, ang))
            x, y = CAM[0] + d * math.cos(a), CAM[1] + d * math.sin(a)
            if free(x, y, r):
                return x, y
        return None

    objs = []
    n_stand = rng.choice([0, 1, 2, 3], p=[.3, .35, .2, .15])
    stand_objs = []
    for i in range(n_stand):
        spot = floor_spot(.155, .45, 1.5, 28)
        if spot is None:
            continue
        yaw = rng.uniform(-math.pi, math.pi)
        footprints.append((spot[0], spot[1], .155))
        o = dict(kind='stand', slot=i, tag=str(rng.choice(TAG_IDS)), pos=[spot[0], spot[1], 0.], yaw=yaw,
                 fp=len(footprints) - 1, used=0)
        objs.append(o)
        stand_objs.append(o)

    def place_item(o, r_xy, allow_stand=True, p_stand=.5):
        """물체 하나를 받침대 위나 바닥에 놓음. o에 pos·support 채움."""
        if allow_stand and stand_objs and rng.random() < p_stand:
            st = stand_objs[rng.integers(len(stand_objs))]
            if st['used'] < 2:
                lim = .1025 - .01 - r_xy
                if lim > 0:
                    for _ in range(20):
                        lx, ly = rng.uniform(-lim, lim, 2)
                        R = Rz(st['yaw'])
                        x, y = np.array(st['pos'][:2]) + (R[:2, :2] @ [lx, ly])
                        ok = all(math.hypot(x - q['pos'][0], y - q['pos'][1]) > r_xy + q['r_xy'] + .005
                                 for q in objs if q.get('on') is st)
                        if ok:
                            st['used'] += 1
                            o.update(pos=[float(x), float(y), STAND_H], placement='stand', on=st)
                            return True
        spot = floor_spot(r_xy + .01)
        if spot is None:
            return False
        footprints.append((spot[0], spot[1], r_xy + .01))
        o.update(pos=[spot[0], spot[1], 0.], placement='floor')
        return True

    n_t = rng.choice([1, 2, 3], p=[.35, .35, .3])
    cls_list = list(rng.choice(M.CLASSES, n_t, replace=n_t > 3 or rng.random() < .3))
    used = {c: 0 for c in M.CLASSES}
    for cls in cls_list:
        if used[cls] >= 3:
            continue
        nv = LIB[cls]['points'].shape[0]
        crushed = rng.random() < .35
        variant = int(rng.integers(1, nv)) if crushed else 0
        lying = rng.random() < .12
        dh = float(rng.uniform(-.02, .02)) if rng.random() < .7 else 0.
        dw = float(rng.uniform(-.01, .01)) if rng.random() < .7 else 0.
        if crushed and CRUSH_SPEC.get(cls):   # 찌그러짐 범위가 정해진 종류는 메시가 이미 범위 안 → 크기 흔들기 안 함
            dh = dw = 0.
        info = LIB_INFO[cls][variant]
        sz = (1 + dw / M.NOMINAL[cls]['d'], 1 + dh / M.NOMINAL[cls]['h'])
        r_xy = max(info['width_m'] * sz[0], info['height_m'] * sz[1] if lying else 0) / 2
        o = dict(kind='target', cls=cls, slot=used[cls], variant=variant, state='crushed' if crushed else 'intact',
                 crush_mode=info['mode'], lying=bool(lying), size_scale=[sz[0], sz[0], sz[1]], dh_mm=dh * 1000,
                 dw_mm=dw * 1000, yaw=float(rng.uniform(-math.pi, math.pi)), roll=float(rng.uniform(-math.pi, math.pi)),
                 color_shift=bool(rng.random() < .3), r_xy=r_xy, seed=int(rng.integers(1 << 30)))
        if place_item(o, r_xy, allow_stand=not lying or rng.random() < .3):
            used[cls] += 1
            objs.append(o)

    has_d = rng.random() < .55
    n_d = int(rng.integers(1, 4)) if has_d else 0
    dused = {k: 0 for k in M.DISTRACTORS}
    for _ in range(n_d):
        k = str(rng.choice(M.DISTRACTORS))
        if dused[k] >= 2:
            continue
        s = int(rng.integers(1 << 30))
        _, _, _, dims = M.distractor_shape(k, np.random.default_rng(s))
        lying = rng.random() < .08 and k not in ('mug', 'short_cyl')
        r_xy = max(dims['width_m'], dims['height_m'] if lying else 0) / 2
        o = dict(kind='distractor', cls=k, slot=dused[k], seed=s, dims=dims, lying=bool(lying),
                 yaw=float(rng.uniform(-math.pi, math.pi)), roll=float(rng.uniform(-math.pi, math.pi)), r_xy=r_xy,
                 color_mode=str(rng.choice(['like_can', 'like_pet', 'like_pack', 'random'])))
        if place_item(o, r_xy, p_stand=.35):
            dused[k] += 1
            objs.append(o)

    if rng.random() < .25:
        spot = floor_spot(.2, 1.0, 2.6, 30)
        if spot:
            footprints.append((spot[0], spot[1], .2))
            objs.append(dict(kind='bin', slot=0, bin=str(rng.choice(BIN_TYPES)), pos=[spot[0], spot[1], 0.],
                             yaw=float(math.atan2(CAM[1] - spot[1], CAM[0] - spot[0]) + rng.normal(0, .4))))
    if rng.random() < .2:
        spot = floor_spot(.2, .7, 2.2, 30)
        if spot:
            footprints.append((spot[0], spot[1], .2))
            objs.append(dict(kind='obstacle', slot=0, pos=[spot[0], spot[1], 0.], yaw=float(rng.uniform(-math.pi, math.pi))))
    return objs, footprints


def sample_walls(rng, footprints):
    """맵 형태: 뒤 벽(늘), 옆 벽(가끔), 무작위 칸막이 0~3개. 각 벽 = (cx, cy, yaw, 길이, 높이, 색)."""
    out = []
    d = rng.uniform(1.3, 3.5)
    yaw = rng.uniform(-35, 35)
    out.append(('back', CAM[0] + d, rng.uniform(-.5, .5), math.radians(90 + yaw), rng.uniform(3, 6)))
    for side in (-1, 1):
        if rng.random() < .45:
            out.append(('side', CAM[0] + rng.uniform(.8, 2.5), side * rng.uniform(.45, 1.6),
                        math.radians(rng.uniform(-15, 15)), rng.uniform(2, 4)))
    n_p = rng.choice([0, 1, 2, 3], p=[.35, .3, .2, .15])
    for _ in range(n_p):
        for _ in range(30):
            L = rng.uniform(.38, 1.2)
            cx, cy = CAM[0] + rng.uniform(.6, 2.6), rng.uniform(-1.3, 1.3)
            yw = rng.uniform(0, math.pi)
            # 칸막이가 물체 자리와 겹치지 않게(선분과 원 거리)
            ux, uy = math.cos(yw), math.sin(yw)
            ok = True
            for (a, b, r) in footprints + [(CAM[0], CAM[1], .35)]:
                t = np.clip((a - cx) * ux + (b - cy) * uy, -L / 2, L / 2)
                if math.hypot(a - (cx + t * ux), b - (cy + t * uy)) < r + .04:
                    ok = False
                    break
            if ok:
                out.append(('partition', cx, cy, yw, L))
                break
    pal = [(.85, .85, .82), (.92, .92, .9), (.7, .7, .68), (.8, .75, .65), (.6, .65, .7)]
    res = []
    for kind, cx, cy, yw, L in out:
        c = pal[rng.integers(len(pal))] if rng.random() < .75 else hsv(rng.random(), rng.uniform(.1, .6), rng.uniform(.4, .9))
        res.append(dict(kind=kind, cx=float(cx), cy=float(cy), yaw=float(yw), length=float(L),
                        height=float(rng.choice([.38, .38, .72])), color=[float(v) for v in c]))
    return res


# ---------------------------------------------------------------- 적용
def obj_rotation(o):
    R = Rz(o['yaw'])
    if o.get('lying'):
        R = R @ Rx(math.pi / 2) @ Rz(o['roll'])
    return R


def target_colors(o, rng):
    cls = o['cls']
    base = np.array(TARGET_COLOR[cls])
    c = {}
    if cls == 'can':
        if o['color_shift']:
            c['body'] = dict(color=hsv(rng.random(), rng.uniform(.45, .95), rng.uniform(.35, .95)),
                             metallic=rng.uniform(.3, .9), rough=rng.uniform(.2, .5))
        else:
            c['body'] = dict(color=tuple(np.clip(base + rng.normal(0, .03, 3), 0, 1)), metallic=.8, rough=rng.uniform(.2, .4))
    elif cls == 'pet':
        if o['color_shift']:
            c['body'] = dict(glass=hsv(rng.random(), rng.uniform(.3, .8), rng.uniform(.5, .95)), frost=rng.uniform(0, .3))
            c['cap'] = dict(color=hsv(rng.random(), rng.uniform(.4, 1), rng.uniform(.3, 1)), metallic=0, rough=.6)
        else:
            c['body'] = dict(glass=tuple(np.clip(base + rng.normal(0, .03, 3), 0, 1)), frost=rng.uniform(0, .1))
            c['cap'] = dict(color=tuple(np.clip(np.array([.1, .35, .8]) + rng.normal(0, .05, 3), 0, 1)), metallic=0, rough=.6)
    else:
        if o['color_shift']:
            c['body'] = dict(color=hsv(rng.random(), rng.uniform(.3, .85), rng.uniform(.45, .95)), metallic=0, rough=.8)
            c['band'] = dict(color=hsv(rng.random(), rng.uniform(.4, 1), rng.uniform(.25, .8)), metallic=0, rough=.6)
        else:
            c['body'] = dict(color=tuple(np.clip(base + rng.normal(0, .02, 3), 0, 1)), metallic=0, rough=.8)
            c['band'] = dict(color=tuple(np.clip(np.array([.2, .55, .3]) + rng.normal(0, .04, 3), 0, 1)), metallic=0, rough=.6)
    return c


def distractor_color(o, rng):
    m = o['color_mode']
    if o['cls'] == 'glass_bottle':
        return dict(glass=hsv(rng.choice([.1, .3, .55, .08]) + rng.normal(0, .03), rng.uniform(.3, .8), rng.uniform(.3, .8)),
                    frost=rng.uniform(0, .3))
    if m == 'like_can':
        return dict(color=tuple(np.clip(np.array(TARGET_COLOR['can']) + rng.normal(0, .05, 3), 0, 1)), metallic=rng.uniform(.5, .9), rough=rng.uniform(.2, .5))
    if m == 'like_pet':
        return dict(color=tuple(np.clip(np.array(TARGET_COLOR['pet']) + rng.normal(0, .05, 3), 0, 1)), metallic=0, rough=.15,
                    opacity=rng.uniform(.35, .7))
    if m == 'like_pack':
        return dict(color=tuple(np.clip(np.array(TARGET_COLOR['pack']) + rng.normal(0, .04, 3), 0, 1)), metallic=0, rough=.8)
    return dict(color=hsv(rng.random(), rng.uniform(.2, .9), rng.uniform(.3, .95)), metallic=rng.uniform(0, .6), rough=rng.uniform(.2, .9))


def set_mat(ins, c):
    if 'glass' in c:
        ins['glass_color'].Set(Gf.Vec3f(*map(float, c['glass'])))
        ins['frosting_roughness'].Set(float(c.get('frost', 0)))
        return
    ins['diffuseColor'].Set(Gf.Vec3f(*map(float, c['color'])))
    ins['metallic'].Set(float(c.get('metallic', 0)))
    ins['roughness'].Set(float(c.get('rough', .5)))
    ins['opacity'].Set(float(c.get('opacity', 1)))


def world_points(o):
    """물체의 세계 좌표 점들(라벨용) — 슬롯 변환과 같은 계산."""
    if o['kind'] == 'target':
        p = LIB[o['cls']]['points'][o['variant']].astype(np.float64) * np.array(o['size_scale'])
    elif o['kind'] == 'distractor':
        p = M.distractor_shape(o['cls'], np.random.default_rng(o['seed']))[0]
    elif o['kind'] == 'stand':
        a = .1025
        p = np.array([[x, y, z] for x in (-a, a) for y in (-a, a) for z in (0, STAND_H)])
    else:
        return None
    R = obj_rotation(o)
    q = p @ R.T
    q[:, 2] -= q[:, 2].min()   # 누운 물체도 받침면에 닿게
    off = np.array(o['pos'])
    o['_zshift'] = -(p @ R.T)[:, 2].min()
    return q + off


def apply(frame, objs, walls_s, rng):
    # 카메라
    m, eye, R_opt = cam_pose(**frame['cam'])
    cam_op.Set(m)
    # 바닥
    fl = frame['floor']
    for name, (mesh, st, ins) in floors.items():
        if name == fl['kind']:
            UsdGeom.Imageable(mesh.GetPrim()).MakeVisible()
            k = FLOOR_SIZE / fl['tile_m']
            ox, oy = fl['off']
            st.Set(Vt.Vec2fArray([(ox, oy), (ox + k, oy), (ox + k, oy + k), (ox, oy + k)]))
            ins['roughness'].Set(fl['rough'])
            if name == 'solid':
                ins['diffuseColor'].Set(Gf.Vec3f(*fl['color']))
            else:
                ins['tint'].Set(Gf.Vec4f(*fl['color'], 1))
        else:
            UsdGeom.Imageable(mesh.GetPrim()).MakeInvisible()
    # 조명
    li = frame['light']
    dome.CreateIntensityAttr().Set(li['dome'])
    dome.CreateColorAttr().Set(Gf.Vec3f(*li['dome_color']))
    sun.CreateIntensityAttr().Set(li['sun'])
    el, az = math.radians(li['sun_elev']), math.radians(li['sun_az'])
    d = -np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])  # 빛 방향
    # DistantLight는 로컬 -Z 방향으로 비춤 → -Z를 d로 돌리는 회전
    z = -d
    x = np.cross([0, 0, 1], z)
    x = x / (np.linalg.norm(x) + 1e-9) if np.linalg.norm(x) > 1e-6 else np.array([1., 0, 0])
    y = np.cross(z, x)
    sun_rot.Set(Gf.Quatf(*quat_from_R(np.stack([x, y, z], 1))))
    bulb.CreateIntensityAttr().Set(li['bulb'])
    bulb_t.Set(Gf.Vec3d(*li['bulb_pos']))
    # 벽
    for i, (c, (t, r, s), ins) in enumerate(walls):
        if i < len(walls_s):
            w = walls_s[i]
            t.Set(Gf.Vec3d(w['cx'], w['cy'], w['height'] / 2))
            r.Set(Gf.Quatf(*quat_from_R(Rz(w['yaw']))))
            s.Set(Gf.Vec3f(w['length'], .03, w['height']))
            ins['diffuseColor'].Set(Gf.Vec3f(*w['color']))
            UsdGeom.Imageable(c.GetPrim()).MakeVisible()
        else:
            UsdGeom.Imageable(c.GetPrim()).MakeInvisible()
    # 물체
    for group in [stands, bins, [obstacle]] + list(targets.values()) + list(distractors.values()):
        for s in group:
            s.hide()
    slot_of = {}
    for o in objs:
        wp = world_points(o)
        if o['kind'] == 'stand':
            s = stands[o['slot']]
            s.vset.SetVariantSelection(o['tag'])
            s.place(o['pos'], quat_from_R(Rz(o['yaw'])))
        elif o['kind'] == 'bin':
            s = bins[0]
            s.vset.SetVariantSelection(o['bin'])
            s.place(o['pos'], quat_from_R(Rz(o['yaw'])))
        elif o['kind'] == 'obstacle':
            s = obstacle
            s.place(o['pos'], quat_from_R(Rz(o['yaw'])))
        elif o['kind'] == 'target':
            s = targets[o['cls']][o['slot']]
            L = LIB[o['cls']]
            s.set_points(L['points'][o['variant']], L['normals'][o['variant']])
            cols = target_colors(o, np.random.default_rng(o['seed']))
            for part, c in cols.items():
                set_mat(s.mats[part], c)
            o['colors'] = {k: {kk: (list(map(float, vv)) if isinstance(vv, tuple) else float(vv)) for kk, vv in v.items()} for k, v in cols.items()}
            pos = np.array(o['pos']) + [0, 0, o['_zshift']]
            s.place(pos, quat_from_R(obj_rotation(o)), o['size_scale'])
        else:
            s = distractors[o['cls']][o['slot']]
            pts, c, idx, _ = M.distractor_shape(o['cls'], np.random.default_rng(o['seed']))
            s.set_points(pts)
            col = distractor_color(o, np.random.default_rng(o['seed'] + 1))
            set_mat(s.mats['body'], col)
            o['colors'] = {'body': {kk: (list(map(float, vv)) if isinstance(vv, tuple) else float(vv)) for kk, vv in col.items()}}
            pos = np.array(o['pos']) + [0, 0, o['_zshift']]
            s.place(pos, quat_from_R(obj_rotation(o)))
        slot_of[s.path] = o
        o['_wp'] = wp
    return eye, R_opt, slot_of


def to_cam(pw, eye, R_opt):
    return (pw - eye) @ R_opt


def project(pc):
    z = pc[:, 2]
    return np.stack([FX * pc[:, 0] / z + CX, FY * pc[:, 1] / z + CY], 1)


def label(objs, eye, R_opt, mask_ids, id_to_path, slot_of):
    """인스턴스 영상 → 물체 번호 마스크 + 라벨 목록."""
    path_to_idx = {}
    out = []
    for k, o in enumerate(objs):
        path_to_idx[[p for p, q in slot_of.items() if q is o][0]] = k + 1
    lut = np.zeros(max([int(i) for i in id_to_path] + [0]) + 1, np.uint8)
    for i, p in id_to_path.items():
        for sp, k in path_to_idx.items():
            if p == sp or p.startswith(sp + '/'):
                lut[int(i)] = k
    mask = lut[np.clip(mask_ids, 0, len(lut) - 1)]
    for k, o in enumerate(objs):
        e = {key: o[key] for key in ('kind', 'cls', 'state', 'crush_mode', 'variant', 'placement', 'lying', 'dh_mm', 'dw_mm',
                                     'color_shift', 'color_mode', 'tag', 'bin', 'colors', 'dims') if key in o}
        e['yaw_deg'] = math.degrees(o['yaw'])
        e['pos_world'] = [float(v) for v in o['pos']]
        if 'size_scale' in o:
            e['size_scale'] = [float(v) for v in o['size_scale']]
        ys, xs = np.nonzero(mask == k + 1)
        e['visible_px'] = int(len(xs))
        e['bbox2d'] = [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1] if len(xs) else None
        wp = o.get('_wp')
        if wp is not None:
            lo, hi = wp.min(0), wp.max(0)
            e['bbox3d_world'] = [lo.tolist(), hi.tolist()]
            ctr = (lo + hi) / 2
            e['center_cam'] = to_cam(ctr[None], eye, R_opt)[0].tolist()     # ROS 광학(x 오른쪽, y 아래, z 앞), m
            e['support_z'] = STAND_H if o.get('placement') == 'stand' else 0.
            e['top_above_support_m'] = float(hi[2] - e['support_z']) if o['kind'] != 'stand' else STAND_H
            pc = to_cam(wp, eye, R_opt)
            if (pc[:, 2] > .05).all():
                uv = project(pc)
                e['bbox2d_proj'] = [float(uv[:, 0].min()), float(uv[:, 1].min()), float(uv[:, 0].max()), float(uv[:, 1].max())]
        if o['kind'] in ('target', 'distractor') and o.get('placement') == 'stand':
            e['stand_index'] = objs.index(o['on'])
        out.append(e)
    return mask, out


# ---------------------------------------------------------------- 보기용 로봇 표시(--gui --view free 때만)
def make_robot_marker():
    """로봇 몸통(대략)과 D435 위치를 반투명 상자로 표시. 몸통은 카메라 뒤라 로봇 카메라 사진에는 안 찍힘."""
    for name, center, size, color in (('Base', (-0.064, 0, 0.057), (0.266, 0.266, 0.094), (.25, .25, .28)),
                                      ('D435', (0.100, 0.0325, 0.0875), (0.025, 0.09, 0.025), (.9, .2, .2))):
        c = UsdGeom.Cube.Define(stage, f'/World/RobotMarker/{name}')
        c.CreateSizeAttr(1)
        c.AddTranslateOp().Set(Gf.Vec3d(*center))
        c.AddScaleOp().Set(Gf.Vec3f(*size))
        mat, _ = preview_mat(f'/World/RobotMarker/{name}_Mat', color, 0, .5, .6)
        bind(c.GetPrim(), mat)


def setup_view():
    if args.view == 'robot':   # 창 화면 = 로봇 카메라
        try:
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = str(cam.GetPath())
        except Exception as e:
            print('viewport camera 설정 실패:', e, flush=True)
    else:                      # 외부 자유 시점: 로봇 뒤 위에서 앞쪽 장면을 내려다봄. 마우스로 돌려 볼 수 있음
        make_robot_marker()
        try:
            from isaacsim.core.rendering_manager import ViewportManager
            ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[-0.9, -1.1, 1.0], target=[0.9, 0.0, 0.05])
        except Exception as e:
            print('자유 시점 설정 실패(마우스로 직접 이동):', e, flush=True)
    print('보기: 마우스 Alt+왼쪽 끌기 = 회전, Alt+가운데 = 이동, 휠 = 확대/축소, F = 선택한 물체로 맞춤', flush=True)


# ---------------------------------------------------------------- 실행
def main():
    out = args.out
    fr = out / 'frames'
    fr.mkdir(parents=True, exist_ok=True)
    lab = out / 'labels.jsonl'
    start = 0
    if lab.exists():
        lines = lab.read_text().splitlines()
        start = len(lines)
    (out / 'meta.json').write_text(json.dumps(dict(
        K=[[FX, 0, CX], [0, FY, CY], [0, 0, 1]], width=W, height=H, cam_base_footprint=CAM.tolist(),
        cam_note='camera_color_optical_frame from simulation/waffle.urdf, level (pitch 0); per-frame jitter in labels',
        depth='uint16 mm distance_to_image_plane, 0 = no hit/>65 m', mask='uint8 object index (k -> objects[k-1])',
        meshes=str(args.meshes), seed=args.seed, subframes=args.subframes, textures=list(TEX)), indent=1))
    if args.gui:
        setup_view()
    # 데우기
    rng0 = np.random.default_rng(999)
    for _ in range(args.warmup):
        fobj, fp = sample_objects(rng0)
        apply(sample_frame(rng0), fobj, sample_walls(rng0, fp), rng0)
        rep.orchestrator.step(rt_subframes=args.subframes)
    t0 = time.time()
    with lab.open('a') as fl:
        for i in range(start, args.n):
            rng = np.random.default_rng([args.seed, i])
            frame = sample_frame(rng)
            objs, fp = sample_objects(rng)
            walls_s = sample_walls(rng, fp)
            eye, R_opt, slot_of = apply(frame, objs, walls_s, rng)
            rep.orchestrator.step(rt_subframes=args.subframes)
            rgb = np.asarray(ann_rgb.get_data())[..., :3].astype(np.uint8)
            depth = np.asarray(ann_depth.get_data(), np.float32)
            inst = ann_inst.get_data()
            ids = np.asarray(inst['data']).astype(np.int64)
            id_to_path = {str(k): v for k, v in inst['info']['idToLabels'].items()}
            mask, objs_l = label(objs, eye, R_opt, ids, id_to_path, slot_of)
            dmm = np.where(np.isfinite(depth) & (depth > 0) & (depth < 65), depth * 1000, 0).astype(np.uint16)
            name = f'{i:06d}'
            Image.fromarray(rgb).save(fr / f'{name}_rgb.jpg', quality=92)
            cv2.imwrite(str(fr / f'{name}_depth.png'), dmm)
            cv2.imwrite(str(fr / f'{name}_mask.png'), mask)
            rec = dict(id=name, seed=args.seed, cam=frame['cam'], floor=frame['floor'], light=frame['light'],
                       walls=walls_s, n_partitions=sum(w['kind'] == 'partition' for w in walls_s),
                       mean_rgb=float(rgb.mean()), objects=objs_l)
            fl.write(json.dumps(rec) + '\n')
            fl.flush()
            if args.gui and args.hold > 0:   # 보기 모드: 장면을 잠시 유지(창이 계속 그려짐)
                t1 = time.time()
                while time.time() - t1 < args.hold and app.is_running():
                    app.update()
            k = i - start + 1
            if k % 50 == 0 or k == 1:
                el = time.time() - t0
                print(f'{i + 1}/{args.n}  {el / k:.3f} s/장  남은 {(args.n - i - 1) * el / k / 60:.1f} 분', flush=True)


def replay():
    """저장 없이 [seed, i] 장면을 다시 놓고 보여 줌. 라벨과 물품 목록이 같은지도 확인해 출력."""
    rows = (args.replay / 'labels.jsonl').read_text().splitlines()
    setup_view()
    ids = (sorted(np.random.default_rng().choice(len(rows), min(args.random, len(rows)), replace=False).tolist())
           if args.random else range(args.ids[0], min(args.ids[1], len(rows))))
    print('볼 장 번호:', list(ids), flush=True)
    for i in ids:
        rng = np.random.default_rng([args.seed, i])
        frame = sample_frame(rng)
        objs, fp = sample_objects(rng)
        walls_s = sample_walls(rng, fp)
        apply(frame, objs, walls_s, rng)
        rep.orchestrator.step(rt_subframes=args.subframes)
        lab = json.loads(rows[i])
        mine = [(o['kind'], o.get('cls')) for o in objs]
        saved = [(o['kind'], o.get('cls')) for o in lab['objects']]
        items = ', '.join(f"{o['cls']}({o.get('state')}, {o.get('placement')})" for o in lab['objects'] if o['kind'] == 'target')
        print(f"장 {lab['id']}: {items} | 사진 {args.replay / 'frames' / (lab['id'] + '_rgb.jpg')}"
              + ('' if mine == saved else '  ※ 라벨과 다름(메시·코드가 바뀌었을 수 있음)'), flush=True)
        t1 = time.time()
        while time.time() - t1 < args.hold and app.is_running():
            app.update()
        if not app.is_running():
            break


if __name__ == '__main__':   # demo.py가 import해 장면 도구(sample_*, apply, 슬롯)를 재사용
    try:
        replay() if args.replay else main()
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        app.close()
