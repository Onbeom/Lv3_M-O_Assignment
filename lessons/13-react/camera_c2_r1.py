#!/usr/bin/env python3
"""Lv3 CAMERA-640x360-01 C2 R1/R2 harness (PC only, no ROS graph, no robot). Runs the camera-pixel functions of one
source folder on recorded orbit frames and writes their outputs as canonical JSON (same input -> same bytes).

    python3 camera_c2_r1.py --src <module dir> --data <orbit_real_v1 or orbit_real_v1_360> --index <index jsonl> --out f.json

Functions: orbit_auto_roi.find_roi (each sampled frame), orbit_auto_roi.combine (groups of 10 consecutive results),
orbit_multi_v1.view_extremes (sampled frames, margin = the default the module would pass), pi_pick_ik detect/track
(stubbed node: identity transform, PARAMS defaults; tests the pixel code path only, not geometry).
Sample: per lap the first 10 rows of the index (still/start) and every 16th row after that.
"""
import argparse, hashlib, importlib, json, math, sys, types
from pathlib import Path

import numpy as np
from PIL import Image


def canon(o):
    if isinstance(o, dict):
        return {str(k): canon(v) for k, v in sorted(o.items()) if k != 'blob'}
    if isinstance(o, (list, tuple)):
        return [canon(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return float(f'{float(o):.9g}')
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.ndarray):
        return canon(o.tolist())
    if isinstance(o, (np.bool_,)):
        return bool(o)
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True)
    ap.add_argument('--data', required=True)
    ap.add_argument('--index', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--no-pick', action='store_true', help='skip pi_pick_ik (needs ROS python env)')
    a = ap.parse_args()
    sys.path.insert(0, str(Path(a.src).resolve()))
    roi = importlib.import_module('orbit_auto_roi')
    multi = importlib.import_module('orbit_multi_v1')
    R = [json.loads(x) for x in Path(a.index).read_text().splitlines()]
    by = {}
    for r in R:
        by.setdefault(r['lap'], []).append(r)
    data = Path(a.data)
    out = dict(src=str(a.src), modules={m.__name__: hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()
                                         for m in (roi, multi)}, find_roi=[], combine=[], view_extremes=[], pick=[])
    pick = None
    if not a.no_pick:
        pick = importlib.import_module('pi_pick_ik')
        out['modules']['pi_pick_ik'] = hashlib.sha256(Path(pick.__file__).read_bytes()).hexdigest()
    for lap in sorted(by):
        rows = sorted(by[lap], key=lambda r: r['i'])
        sample = rows[:10] + rows[10::16]
        lapdir = data / Path(rows[0]['rgb']).parent.parent
        info = json.loads((lapdir / 'camera_info.json').read_text())
        frames = {}
        for x in (lapdir / 'frames.jsonl').read_text().splitlines() if (lapdir / 'frames.jsonl').exists() else []:
            f = json.loads(x); frames[f['i']] = f
        if not frames:   # converted folder: frames.jsonl lives in the source folder only (no pixel fields used here)
            src_lap = Path(str(lapdir).replace('orbit_real_v1_360', 'orbit_real_v1'))
            for x in (src_lap / 'frames.jsonl').read_text().splitlines():
                f = json.loads(x); frames[f['i']] = f
        K = info['k']; res10 = []
        for n, r in enumerate(sample):
            f = frames[r['i']]
            depth = np.asarray(Image.open(data / r['depth']))
            fr = roi.find_roi(depth, K, f['cam_to_odom'], f['odom'][:2])
            out['find_roi'].append(dict(lap=lap, i=r['i'], res=canon(fr)))
            if n < 10:
                res10.append(fr)
            T_base = multi.pose_mat(*f['odom'])
            W, H = info['width'], info['height']
            m = multi.default_margin_px(K, W, H) if hasattr(multi, 'default_margin_px') else 40
            for rr in ((0.45, 0.55), (0.40, 0.60)):
                try:
                    v = multi.view_extremes(np.array(f['cam_to_odom']), T_base, K, rr[0], rr[1], f.get('phi', 0.0),
                                            math.radians(10), 0.17, W, H, m)
                except Exception as e:   # fail-closed refusals are outputs too
                    v = f'EXC {type(e).__name__}: {e}'
                out['view_extremes'].append(dict(lap=lap, i=r['i'], r=list(rr), res=canon(v)))
            if pick is not None and n % 4 == 0:
                rgb = np.asarray(Image.open(data / r['rgb']).convert('RGB'))
                out['pick'].append(dict(lap=lap, i=r['i'], res=run_pick(pick, rgb, depth, info)))
        if len(res10) == 10:
            out['combine'].append(dict(lap=lap, res=canon(roi.combine(res10))))
    Path(a.out).write_text(json.dumps(out, sort_keys=True, ensure_ascii=False))
    print(a.out, hashlib.sha256(Path(a.out).read_bytes()).hexdigest()[:8],
          {k: len(v) for k, v in out.items() if isinstance(v, list)})


def run_pick(pick, rgb, depth, info):
    H, W = rgb.shape[:2]
    cm = types.SimpleNamespace(data=rgb.tobytes(), height=H, width=W, step=W * 3, encoding='rgb8')
    dm = types.SimpleNamespace(data=depth.astype(np.uint16).tobytes(), height=depth.shape[0], width=depth.shape[1],
                               header=types.SimpleNamespace(frame_id='camera_color_optical_frame'))
    im = types.SimpleNamespace(k=info['k'], width=info['width'], height=info['height'])
    stub = types.SimpleNamespace(color=cm, depth=dm, info=im, track_u=None, p=lambda k: pick.PARAMS[k],
                                 transform=lambda t, s, pts: np.asarray(pts, float), status=lambda *x, **k: None,
                                 save_debug=lambda *x, **k: None)
    res = {}
    for c in ('red', 'green', 'blue', 'yellow'):
        for name, fn in (('detect', lambda: pick.PickIK.detect(stub, c)), ('track', lambda: pick.PickIK.track(stub, c))):
            try:
                v = fn()
            except Exception as e:
                v = f'EXC {type(e).__name__}: {e}'
            res[f'{name}_{c}'] = canon(v)
        stub.track_u = 300.0
        try:
            res[f'track_prev_{c}'] = canon(pick.PickIK.track(stub, c))
        except Exception as e:
            res[f'track_prev_{c}'] = f'EXC {type(e).__name__}: {e}'
        stub.track_u = None
    return res


if __name__ == '__main__':
    main()
