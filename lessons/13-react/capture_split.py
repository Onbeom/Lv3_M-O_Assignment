#!/usr/bin/env python3
"""Per-run validation split for orbit captures (Lv3-approved 2026-12-04).

Each run (item x orientation) gets 6 validation blocks of 6 deg (36 deg = 10 %), one per 60 deg sector, at a
seeded random position inside the sector (seed = run_id, so the same run always gives the same split).
Frames within 5 deg of a block are 'gap' (used by neither train nor val). Blocks prefer a position that holds a
key_view angle (key views go to validation first). Angle = command.progress_rad of each saved frame.
Limit: this is interpolation-view validation of the same object/run, not a generalisation test. Independent
evaluation uses other runs (re-capture, standing<->lying, other items) or real operation scenes.

usage: capture_split.py RUN_DIR [RUN_DIR ...]   -> writes RUN_DIR/split_v1.json (refuses to overwrite)
"""
import hashlib
import json
import math
import random
import sys
from pathlib import Path

SECTORS, BLOCK_DEG, GAP_DEG = 6, 6., 5.
SCHEMA = 'orbit_split_v1'


def blocks(run_id, key_views=30):
    rnd = random.Random(int(hashlib.sha256(run_id.encode()).hexdigest()[:16], 16))
    span = 360. / SECTORS
    kv = [i * 360. / key_views for i in range(key_views)] if key_views else []
    out = []
    for s in range(SECTORS):
        lo, hi = s * span + GAP_DEG, (s + 1) * span - GAP_DEG - BLOCK_DEG     # gaps stay inside the sector
        starts = [lo + k for k in range(int(hi - lo) + 1)]
        with_kv = [a for a in starts if any(a <= v < a + BLOCK_DEG for v in kv)]
        a = rnd.choice(with_kv or starts)
        out.append((a, a + BLOCK_DEG))
    return out


def label(deg, bl):
    for a, b in bl:
        if a <= deg < b:
            return 'val'
    for a, b in bl:
        if a - GAP_DEG <= deg < b + GAP_DEG:
            return 'gap'
    return 'train'


def split_run(run_dir):
    run_dir = Path(run_dir)
    out = run_dir / 'split_v1.json'
    if out.exists():
        raise FileExistsError(f'{out} exists (split is fixed per run)')
    rows = [json.loads(x) for x in (run_dir / 'frames.jsonl').read_text().splitlines() if x.strip()]
    if not rows:
        raise ValueError('no frames')
    run_id = rows[0].get('run_id') or run_dir.name
    bl = blocks(run_id, rows[0].get('key_views') or 30)
    frames, counts, max_deg = {}, {'train': 0, 'val': 0, 'gap': 0, 'no_angle': 0}, 0.
    for r in rows:
        p = (r.get('command') or {}).get('progress_rad')
        if type(p) not in (int, float) or not math.isfinite(p):
            frames[r['id']] = 'no_angle'; counts['no_angle'] += 1; continue
        deg = math.degrees(p); max_deg = max(max_deg, deg)
        lab = label(deg % 360., bl)
        frames[r['id']] = lab; counts[lab] += 1
    n = sum(counts[k] for k in ('train', 'val', 'gap'))
    res = dict(schema=SCHEMA, run_id=run_id, blocks_deg=bl, block_deg=BLOCK_DEG, gap_deg=GAP_DEG, counts=counts,
               val_fraction=counts['val'] / n if n else None, lap_deg=max_deg,
               warnings=(['lap < 360 deg: val fraction not 10 %'] if max_deg < 359. else []) +
                        (['frames without angle are excluded'] if counts['no_angle'] else []),
               limitation='same-run interpolation validation, not generalisation', frames=frames)
    out.write_text(json.dumps(res, indent=1))
    return res


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    for d in sys.argv[1:]:
        r = split_run(d)
        print(d, r['counts'], 'val %.3f' % (r['val_fraction'] or 0), r['warnings'])
