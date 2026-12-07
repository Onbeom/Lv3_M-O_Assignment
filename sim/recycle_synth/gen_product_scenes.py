"""Independent planned-scene renderer. Plain geometry supplement, not real R6 validation.
Derived from reviewed gen_products.py rendering path; original remains unchanged.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

CLASSES = ('can', 'pet', 'pack')
W, H = 640, 480
FX = FY = 457.6
K = np.array([[FX, 0, W/2], [0, FY, H/2], [0, 0, 1]])


def check(root):
    from PIL import Image
    meta = json.loads((root/'meta.json').read_text())
    rows = [json.loads(x) for x in (root/'labels.jsonl').read_text().splitlines()]
    assert len(rows) == meta['frames_requested']
    stats = {'frames': len(rows), 'placed_objects': 0, 'visible_objects': 0, 'min_visible_pixels': W*H}
    for row in rows:
        stem = root/'frames'/row['id']
        rgb = np.asarray(Image.open(str(stem)+'_rgb.jpg'))
        depth = np.asarray(Image.open(str(stem)+'_depth.png'))
        mask = np.asarray(Image.open(str(stem)+'_mask.png'))
        assert rgb.shape == (H,W,3) and depth.shape == mask.shape == (H,W)
        assert set(np.unique(mask)) <= {0,1,2,3}
        assert np.any(depth > 0)
        assert [o['cls'] for o in row['objects']] == list(CLASSES)
        stats['placed_objects'] += 3
        for o in row['objects']:
            pixels = mask == o['instance_id']
            yy, xx = np.nonzero(pixels)
            assert len(xx) == o['visible_px']
            bbox = [int(xx.min()), int(yy.min()), int(xx.max()+1), int(yy.max()+1)] if len(xx) else None
            assert bbox == o['bbox2d']
            assert abs(o['min_world_z']) < 1e-8
            if len(xx):
                assert np.all(depth[pixels] > 0), 'visible object missing depth'
                assert o['bbox2d_proj'] is not None
                bx = o['bbox2d_proj']
                assert bbox[0] >= bx[0]-3 and bbox[2] <= bx[2]+3
                assert bbox[1] >= bx[1]-3 and bbox[3] <= bx[3]+3
                stats['visible_objects'] += 1
                stats['min_visible_pixels'] = min(stats['min_visible_pixels'], len(xx))
        # Conservative final world XY AABB checks after all deformation/rotations.
        for i, a in enumerate(row['objects']):
            for b in row['objects'][i+1:]:
                alo, ahi = np.asarray(a['world_aabb'])
                blo, bhi = np.asarray(b['world_aabb'])
                assert np.any((ahi[:2]+.01 < blo[:2]) | (bhi[:2]+.01 < alo[:2]))
    stats['rgb_depth_mask_aligned'] = True
    stats['note'] = 'mask pixels match saved labels; projections within 3px; not real-world validation'
    (root/'validation.json').write_text(json.dumps(stats, indent=2))
    print(json.dumps(stats), flush=True)
    return stats


def rotation(yaw, lying, roll):
    c, s = np.cos(yaw), np.sin(yaw)
    rz = np.array([[c,-s,0],[s,c,0],[0,0,1]])
    a = math.pi/2 if lying else 0
    ca, sa = np.cos(a), np.sin(a)
    ry = np.array([[ca,0,sa],[0,1,0],[-sa,0,ca]])
    cr, sr = np.cos(roll), np.sin(roll)
    return rz @ ry @ np.array([[cr,-sr,0],[sr,cr,0],[0,0,1]])


def main(args):
    from external_experiment import gpu_info
    from external_gpu_guard import guard
    gpu_guard=guard(gpu_info(),json.loads(args.baseline.read_text()))
    plan=json.loads((args.scenes/'plan.json').read_text())
    rows=[json.loads(x) for x in (args.scenes/'scenes.jsonl').read_text().splitlines()]
    if plan['seed']!=args.seed:raise ValueError('plan seed mismatch')
    if plan['status']!='planned_only' or plan['frames_planned']!=180 or len(rows)!=180:raise ValueError('unexpected scene plan')
    for cls in CLASSES:
        if hashlib.sha256((args.meshes/f'{cls}.npz').read_bytes()).hexdigest()!=plan['source_mesh_sha256'][cls]:raise ValueError('mesh changed since planning')
    if args.n==12:rows=[r for r in rows if int(r['id']) in (*range(4),*range(120,124),*range(150,154))]
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'width': W, 'height': H})
    try:
        import omni.usd
        import omni.replicator.core as rep
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt
        from PIL import Image
        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        root = args.out
        root.mkdir(parents=True, exist_ok=False)
        (root/'frames').mkdir()
        spec = json.loads((args.meshes/'report.json').read_text())
        data = {c: np.load(args.meshes/f'{c}.npz') for c in CLASSES}
        materials = {}
        for name, color, metal, rough in [('floor',(.55,.55,.55),0,.9),
                                          ('can',(.65,.025,.03),.7,.35),
                                          ('pet',(.4,.7,.8),0,.25),('pack',(.35,.18,.1),0,.8)]:
            mat = UsdShade.Material.Define(stage, f'/World/Mat_{name}')
            shader = UsdShade.Shader.Define(stage, f'/World/Mat_{name}/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            color_attr = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
            color_attr.Set(Gf.Vec3f(*color))
            shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal)
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            materials[name] = (mat, color_attr)
        floor = UsdGeom.Mesh.Define(stage, '/World/Floor')
        floor.CreatePointsAttr([(-1,-1,0),(3.4,-1,0),(3.4,3,0),(-1,3,0)])
        floor.CreateFaceVertexCountsAttr([4]); floor.CreateFaceVertexIndicesAttr([0,1,2,3])
        UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(materials['floor'][0])
        mesh = {}
        for cls in CLASSES:
            m = UsdGeom.Mesh.Define(stage, '/World/'+cls)
            m.CreateFaceVertexCountsAttr(data[cls]['counts'].tolist())
            m.CreateFaceVertexIndicesAttr(data[cls]['indices'].tolist())
            m.CreateSubdivisionSchemeAttr('none')
            UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(materials[cls][0])
            mesh[cls] = m
        dome = UsdLux.DomeLight.Define(stage, '/World/Light')
        dome.CreateIntensityAttr(1000)
        cam = UsdGeom.Camera.Define(stage, '/World/Camera')
        cam.CreateHorizontalApertureAttr(20.0); cam.CreateVerticalApertureAttr(15.0)
        cam.CreateFocalLengthAttr(14.3); cam.CreateClippingRangeAttr(Gf.Vec2f(.01,20))
        op = cam.AddTransformOp()
        rp = rep.create.render_product(str(cam.GetPath()), (W,H))
        rgb_ann = rep.AnnotatorRegistry.get_annotator('rgb')
        depth_ann = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        mask_ann = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation_fast')
        for annotator in (rgb_ann, depth_ann, mask_ann): annotator.attach(rp)
        hashes = {c: hashlib.sha256((args.meshes/f'{c}.npz').read_bytes()).hexdigest() for c in CLASSES}
        meta = dict(dataset='product_shape_supplement_v3', frames_requested=args.n, seed=args.seed, K=K.tolist(),
                    width=W, height=H, mesh_hashes=hashes, product_spec=spec['spec'],
                    scene_plan_sha256=hashlib.sha256((args.scenes/'scenes.jsonl').read_bytes()).hexdigest(),
                    gpu_guard=gpu_guard,training_eligible=False,split_variants=plan['split_variants'],
                    depth='camera optical Z distance_to_image_plane in uint16 millimetres; invalid/outside(0,20m) = 0',
                    instance_ids={'can':1,'pet':2,'pack':3},
                    limitations='approximate opaque materials without printing; random experimental camera, not calibrated R6 pose; render-only deformations')
        (root/'meta.json').write_text(json.dumps(meta, indent=2))
        with (root/'labels.jsonl').open('w') as labels:
            for frame,planned in enumerate(rows):
                rng = np.random.default_rng(planned['frame_seed'])
                eye=np.array(planned['camera_eye']);ropt=np.array(planned['optical_rotation_world'])
                rusd=ropt@np.diag([1.,-1.,-1.])
                pitch=math.asin(-ropt[2,2])
                matrix = Gf.Matrix4d(1)
                matrix.SetRotateOnly(Gf.Matrix3d(*rusd.T.flatten().tolist()))
                matrix.SetTranslateOnly(Gf.Vec3d(*eye)); op.Set(matrix)
                objects, bounds = [], []
                for instance, cls in enumerate(CLASSES,1):
                    obj=planned['objects'][instance-1]
                    if obj['cls']!=cls:raise ValueError('class ordering changed')
                    variant=obj['variant'];lying=obj['lying'];yaw=obj['yaw'];roll=obj['roll']
                    world=data[cls]['points'][variant].astype(float)@np.array(obj['rotation']).T+np.array(obj['translation'])
                    lo,hi=world.min(0),world.max(0)
                    if not np.allclose([lo,hi],obj['world_aabb'],atol=1e-8):raise ValueError('planned geometry mismatch')
                    bounds.append((lo,hi))
                    mesh[cls].GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(world.astype(np.float32)))
                    optical = (world-eye) @ ropt
                    uv = optical[:,:2]/optical[:,2,None]*[FX,FY]+[W/2,H/2]
                    bbox_proj = [float(uv[:,0].min()),float(uv[:,1].min()),float(uv[:,0].max()),float(uv[:,1].max())] if np.all(optical[:,2]>.01) else None
                    objects.append(dict(cls=cls,instance_id=instance,variant=variant,
                                        state='intact' if variant==0 else 'crushed',lying=lying,yaw=float(yaw),roll=float(roll),
                                        min_world_z=float(world[:,2].min()),world_aabb=[lo.tolist(),hi.tolist()],bbox2d_proj=bbox_proj))
                brightness = planned['light_intensity']; dome.GetIntensityAttr().Set(brightness)
                floor_color = np.array(planned['floor_color']); materials['floor'][1].Set(Gf.Vec3f(*floor_color))
                for _ in range(12 if frame == 0 else 1): rep.orchestrator.step(rt_subframes=4)
                rgb = np.asarray(rgb_ann.get_data())[...,:3].astype(np.uint8)
                depth = np.asarray(depth_ann.get_data(),dtype=np.float32)
                inst = mask_ann.get_data(); raw = np.asarray(inst['data'])
                mask = np.zeros((H,W),dtype=np.uint8)
                paths = {str(k): str(v) for k,v in inst['info']['idToLabels'].items()}
                for key, path in paths.items():
                    for number, cls in enumerate(CLASSES,1):
                        if path == '/World/'+cls or path.startswith('/World/'+cls+'/'): mask[raw == int(key)] = number
                valid = np.isfinite(depth) & (depth>0) & (depth<20)
                mm = np.where(valid,depth*1000,0)
                assert np.max(mm) < 65536
                for o in objects:
                    yy,xx = np.nonzero(mask==o['instance_id']); o['visible_px']=int(len(xx))
                    o['bbox2d']=[int(xx.min()),int(yy.min()),int(xx.max()+1),int(yy.max()+1)] if len(xx) else None
                    b=o['bbox2d_proj']; o['screen_clipped']=b is None or b[0]<0 or b[1]<0 or b[2]>=W or b[3]>=H
                    o['visibility']='visible' if len(xx) else 'occluded_or_outside'
                focus=int(planned['id'])%3+1
                focus_obj=next(o for o,p in zip(objects,planned['objects']) if p['zone']==focus)
                if focus_obj['visible_px']<100 or focus_obj['screen_clipped']:raise ValueError('focus product is not fully visible at >=100px')
                name=planned['id']
                Image.fromarray(rgb).save(root/'frames'/f'{name}_rgb.jpg',quality=92)
                Image.fromarray(mm.astype(np.uint16)).save(root/'frames'/f'{name}_depth.png')
                Image.fromarray(mask).save(root/'frames'/f'{name}_mask.png')
                labels.write(json.dumps(dict(id=name,split=planned['split'],frame_seed=planned['frame_seed'],camera_eye=eye.tolist(),
                                             optical_rotation_world=ropt.tolist(),pitch_deg=math.degrees(pitch),
                                             light_intensity=brightness,floor_color=floor_color.tolist(),objects=objects))+'\n')
                labels.flush(); print(f'frame {frame+1}/{args.n}',flush=True)
        check(root)
    finally:
        app.close()


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--meshes',type=Path,default=Path('artifacts/recycle_products_v2/meshes_draft2'))
    ap.add_argument('--n',type=int,choices=(12,180),default=12)
    ap.add_argument('--scenes',type=Path,default=Path('artifacts/recycle_products_v3/scene_plan'))
    ap.add_argument('--baseline',type=Path,default=Path('artifacts/external_training_v1/rustdesk_baseline.json'))
    ap.add_argument('--seed',type=int,default=20261204)
    ap.add_argument('--check',action='store_true')
    args=ap.parse_args()
    if args.check:check(args.out)
    else:main(args)
