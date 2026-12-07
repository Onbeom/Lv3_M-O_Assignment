"""Lv3 L3-30 F4 side check: carried item (4 shapes x standing/lying) vs robot links at drive_v2 centre and the look
sweep ends (FCL binary, nominal geometry). Model only; no device. Items as in f4_lidar_occlusion.
Pairs with the gripper fingers are reported but expected (the item is held between them).
Run: python3 f4_item_clearance.py <new out_dir>"""
import hashlib, json, math, subprocess, sys, tempfile, time
from pathlib import Path
import numpy as np
import drive_pose_contract_v2 as D2
import f4_lidar_occlusion as F
from camera_surface_audit import export_geometry
from capture_limits_fcl import URDF, REPO, BIN
from nominal_urdf_fk import Tree

FINGERS = {'gripper_left_link', 'gripper_right_link', 'end_effector_link', 'dummy_mimic_fix'}


DEPTHS_M = (0., -.02, -.04)     # item centre shifted back along the gripper x axis (grip depth sensitivity)


def item_block(item, grasp, t_ee, dx=0.):
    z0f, z1f = F.GRASPS[grasp]; h = item['h']
    t = t_ee.copy(); t[:3, 3] = t_ee[:3, 3] + t_ee[:3, 2] * ((z0f + z1f) / 2 * h) + t_ee[:3, 0] * dx
    head = f"item 0 C {item['r']} {h}" if item['kind'] == 'cyl' else f"item 0 B {item['b']} {item['a']} {h}"
    return head + '\n' + ' '.join(format(float(x), '.17g') for x in t[:3, :].reshape(-1)) + '\n'


def run(urdf, q, item, grasp, dx=0.):
    data, _ = export_geometry(str(urdf), str(REPO), q, .01)
    tree = Tree(str(urdf)); pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    ee = tree.transform('end_effector_link', pos, root='base_footprint')
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n' + rest + item_block(F.ITEMS[item], grasp, ee, dx)
    with tempfile.TemporaryDirectory(prefix='p3-f4i-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    best, fing = None, None
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if 'item' not in (a, b): continue
        other = b if a == 'item' else a
        rec = (x['min_distance_m'], other)
        if other in FINGERS:
            fing = rec if fing is None or rec[0] < fing[0] else fing
        elif best is None or rec[0] < best[0]:
            best = rec
    return dict(min_m=round(best[0], 4), nearest=best[1], fingers_min_m=None if fing is None else round(fing[0], 4))


def main(out):
    out = Path(out)
    if out.exists(): raise SystemExit('output folder exists')
    out.mkdir(parents=True)
    c = list(D2.CENTER_LOGICAL); th = D2.LOOK_THETA_RAD
    poses = {'centre': c, 'look_minus': [c[0] - th] + c[1:], 'look_plus': [c[0] + th] + c[1:]}
    rows = {}
    t0 = time.time()
    for it in F.ITEMS:
        for gr in F.GRASPS:
            for dx in DEPTHS_M:
                rows[f'{it}/{gr}/dx{int(round(dx * 1000))}mm'] = {k: run(URDF, q, it, gr, dx) for k, q in poses.items()}
    rep = dict(schema='f4_item_clearance_v1', contract_sha=D2.contract_sha(), poses=poses, rows=rows,
               pass_m=.010, all_pass=all(v['min_m'] >= .010 for r in rows.values() for v in r.values()),
               elapsed_s=round(time.time() - t0, 1), script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               limitations=['nominal URDF lidar box (68 mm); item vs lidar is covered by the occlusion table (item never reaches the scan height)',
                            'item rigid, centred on end_effector_link origin shifted back 0/20/40 mm along gripper x; finger contact with the item is expected and reported separately',
                            'no swept-volume check between poses'])
    (out / 'clearance.json').write_text(json.dumps(rep, indent=1))
    return rep


if __name__ == '__main__':
    r = main(sys.argv[1])
    for k, v in r['rows'].items(): print(k, v)
    print('all_pass', r['all_pass'])
