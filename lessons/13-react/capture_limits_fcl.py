"""Nominal FCL check of LIM_CAPTURE: corners + all box edges at <=1 deg (+ center).
Counts only NON-adjacent pairs that involve a moving arm part; robot-body-internal pairs are ignored.
Writes JSON (execution_allowed=false). File/model only: no ROS, serial or device access.
Run: python3 capture_limits_fcl.py ../../artifacts/capture_limits_v1/fcl_check.json [--workers 4]
"""
import argparse, hashlib, json, os, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from camera_surface_audit import export_geometry
import capture_limits as CL

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
URDF = REPO / 'artifacts/r6_nominal_v1/robot.urdf'
BIN = REPO / 'artifacts/capture_limits_v1/fcl_distance_probe'
ARM = {'link2', 'link3', 'link4', 'link5', 'gripper_left_link', 'gripper_right_link', 'wrist_bracket', 'camera_link'}
ADJ = {frozenset(p) for p in [('base_link', 'link1'), ('link1', 'link2'), ('link2', 'link3'), ('link3', 'link4'),
       ('link4', 'link5'), ('link5', 'gripper_left_link'), ('link5', 'gripper_right_link'), ('link5', 'wrist_bracket'),
       ('wrist_bracket', 'camera_link'), ('link5', 'camera_link'), ('base_link', 'base_scan'),
       ('gripper_left_link', 'gripper_right_link')]}


def relevant(a, b):
    return a != b and frozenset((a, b)) not in ADJ and (a in ARM or b in ARM)


def check(q, grip=.01):
    data, _ = export_geometry(str(URDF), str(REPO), q, grip)
    with tempfile.TemporaryDirectory(prefix='p3-cap-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    pairs = json.loads(r.stdout)['pairs']
    rel = [(x['a'][0], x['b'][0], x['min_distance_m']) for x in pairs if relevant(x['a'][0], x['b'][0])]
    worst = min(rel, key=lambda t: t[2])
    contacts = sorted({f'{a}~{b}' for a, b, d in rel if d <= 0})
    return dict(q=[round(v, 6) for v in q], min_distance_m=round(worst[2], 5), worst_pair=f'{worst[0]}~{worst[1]}', contacts=contacts)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--workers', type=int, default=4)
    a = ap.parse_args()
    poses = [list(CL.READ3_LOGICAL)] + CL.edge_samples(step_deg=1.)
    t = time.time()
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(check, poses, chunksize=8))
    bad = [r for r in rows if r['contacts'] or r['min_distance_m'] < CL.MIN_CLEAR_M]
    worst = sorted(rows, key=lambda r: r['min_distance_m'])[:10]
    out = dict(schema='capture_limits_fcl_v1', execution_allowed=False, physical_pose_certified=False,
               envelope_id=CL.ENVELOPE_ID, limits_logical=CL.LIM_CAPTURE, limits_sha256=CL.limits_sha(),
               center_logical=list(CL.READ3_LOGICAL), margin_deg=list(CL.MARGIN_DEG), min_clear_m=CL.MIN_CLEAR_M,
               sampling='16 corners + 32 edges at <=1 deg + center', n_poses=len(rows), elapsed_s=round(time.time() - t, 1),
               passed=not bad, n_failed=len(bad), failed=bad[:50], worst=worst, center=rows[0],
               urdf_sha256=sha(URDF), binary_sha256=sha(BIN), source_sha256=sha(__file__), limits_module_sha256=sha(CL.__file__),
               ignored_pairs='adjacent joints/fixed mounts and robot-body-internal pairs (no arm part)',
               limitations=['nominal URDF meshes; no cable, real tolerance or payload model',
                            'box faces/interior sampled only via edges+corners; per-move waypoints are checked separately by r6_capture_move plan',
                            'gripper fixed at 0.01 m'])
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ('passed', 'n_poses', 'n_failed', 'elapsed_s', 'limits_sha256')}), json.dumps(worst[:3]))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main())
