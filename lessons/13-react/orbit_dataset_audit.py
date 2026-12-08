#!/usr/bin/env python3
"""Audit of the 12-07 real orbit captures (read only: the originals are never written).

For every capture folder under artifacts/orbit_real_v1 (run_1207_*, lap1_1557, the top-level 14:xx folders):
summary reason / lap / still_s, rgb/depth/frames counts, PNG decode check (size, mode, depth dtype),
frame <-> file pairing, and content hashes to find duplicate copies across folders.
    python3 lessons/13-react/orbit_dataset_audit.py  ->  artifacts/orbit_train_v1/audit.json + AUDIT.md
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / 'artifacts/orbit_real_v1'
OUT = REPO / 'artifacts/orbit_train_v1'


def capture_dirs():
    for p in sorted(SRC.rglob('frames.jsonl')):
        yield p.parent


def audit(d):
    s = json.loads((d / 'summary.json').read_text()) if (d / 'summary.json').exists() else {}
    frames = [json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines() if x.strip()]
    rgb = sorted((d / 'rgb').glob('*.png')) if (d / 'rgb').is_dir() else []
    dep = sorted((d / 'depth').glob('*.png')) if (d / 'depth').is_dir() else []
    bad, hashes = [], []
    # Lv3 CAMERA-640x360-01 C2: expected size from this lap's camera_info.json (missing/unreadable -> every file bad)
    try:
        ci = json.loads((d / 'camera_info.json').read_text())
        want = (int(ci['height']), int(ci['width']))
    except Exception as e:  # noqa: BLE001
        want = None
        bad.append(('camera_info.json', 'missing/unreadable: %r' % (e,)))
    for p in rgb + dep:
        try:
            with Image.open(p) as im:
                im.load()
                a = np.asarray(im)
            if p.parent.name == 'rgb' and (want is None or a.shape[:2] != want or a.ndim != 3):
                bad.append((p.name, 'rgb shape %s' % (a.shape,)))
            if p.parent.name == 'depth' and (want is None or a.shape != want or a.dtype not in (np.uint16, np.int32)):
                bad.append((p.name, 'depth %s %s' % (a.shape, a.dtype)))
        except Exception as e:  # noqa: BLE001 - report every unreadable file
            bad.append((p.name, repr(e)[:120]))
        if p.parent.name == 'rgb':
            hashes.append(hashlib.sha256(p.read_bytes()).hexdigest())
    names_rgb = {p.stem for p in rgb}
    names_dep = {p.stem for p in dep}
    return dict(
        path=str(d.relative_to(SRC)), name=d.name, item=s.get('item'), orientation=s.get('orientation'),
        started=s.get('started'), reason=s.get('reason'), lap_deg=s.get('lap_deg'), still_s=s.get('still_s'),
        version=s.get('version'), frames=len(frames), rgb=len(rgb), depth=len(dep),
        rgb_without_depth=len(names_rgb - names_dep), depth_without_rgb=len(names_dep - names_rgb),
        bad_files=bad, saved=s.get('frames_saved'), dropped=s.get('frames_dropped_queue'),
        max_radius_err_m=s.get('max_radius_err_m'), target_shift_m=s.get('target_shift_m'),
        rgb_hash_set=hashlib.sha256(''.join(sorted(hashes)).encode()).hexdigest()[:16] if hashes else None)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [audit(d) for d in capture_dirs()]
    by_set = {}
    for r in rows:
        if r['rgb_hash_set']:
            by_set.setdefault(r['rgb_hash_set'], []).append(r['path'])
    for r in rows:
        r['duplicate_of'] = [p for p in by_set.get(r['rgb_hash_set'], []) if p != r['path']]
    (OUT / 'audit.json').write_text(json.dumps(rows, indent=1, ensure_ascii=False))
    for r in rows:
        print(r['path'], r['reason'], r['lap_deg'], 'still', r['still_s'], 'n', r['frames'], r['rgb'], r['depth'],
              'bad', len(r['bad_files']), 'dup', len(r['duplicate_of']), file=sys.stdout)


if __name__ == '__main__':
    main()
