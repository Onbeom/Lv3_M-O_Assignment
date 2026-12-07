#!/usr/bin/env python3
"""Training index for the 12-07 real orbit captures. Originals in artifacts/orbit_real_v1 are only read.

Inputs: artifacts/orbit_train_v1/audit.json (orbit_dataset_audit.py) and boxes_depth.jsonl (orbit_auto_roi
find_roi per frame, d8ca79a9). Output: artifacts/orbit_train_v1/index_v1.jsonl + INDEX_v1.json (counts, sha).

- Laps used: the 12 lap_complete folders under run_1207_* (no still_s > 0, no lap1_1557 copy, no 14:xx runs).
- Labels: item from the folder name, checked against the photos (12-07). Orientation is normalised:
  chocoemong 'lying' (16:07) is lying on the narrow side like matcha 'lying_narrow' -> 'lying_narrow'
  (aspect check: side h/w .496 vs lying_wide .436, end-on w/h .464 vs .691; photos in sheets/lying_faces_crop.jpg).
  Cylinders (coke, pokeball) keep 'lying'.
- Split: capture_split.blocks (Lv3 12-04 rule: 6 val blocks of 6 deg per lap, 5 deg gap, seed = lap id).
  'align' frames are excluded. Angle = lap_rad (odom based; spacing is uneven, not a pose truth).
- Box: depth box when find_roi found exactly one object, else none. For the transparent pokeball_soda220_nolabel the
  depth box is pieces merged (cap + base), so box_quality = 'transparent_partial'. Depth, radius and target_odom are
  NOT labels. gripper_frac = share of the box covered by the fixed gripper mask (pixels dark in >= 95 % of frames).
"""
import hashlib, json, math, sys
from pathlib import Path
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import capture_split as CS

REPO = Path(__file__).resolve().parents[2]
SRC, OUT = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
ORIENT_FIX = {'chocoemong190_choco_lying_20261207-160712': 'lying_narrow'}
FIX_REASON = ('photo aspect: side h/w .496 (lying_wide .436), end-on w/h .464 (lying_wide .691) -> narrow 118x37 face on '
              'the floor, same as matcha lying_narrow (sheets/lying_faces_crop.jpg); folder name unchanged')
NAME = sys.argv[1] if len(sys.argv) > 1 else 'v1'   # v1b (Lv3 ORBIT-TRAIN-01 T6): + orientation_original/fix fields


def gripper_mask(laps, step=25):
    acc, n = None, 0
    for r in laps:
        for p in sorted((SRC / r['path'] / 'rgb').glob('*.png'))[::step]:
            v = np.asarray(Image.open(p).convert('HSV'))[..., 2] < 70
            acc = v.astype(np.int32) if acc is None else acc + v
            n += 1
    return acc >= 0.95 * n


def main():
    audit = json.loads((OUT / 'audit.json').read_text())
    laps = [r for r in audit if r['reason'] == 'lap_complete' and r['path'].startswith('run_1207_')
            and not r['still_s'] and r['rgb'] == r['depth'] == r['frames']]
    assert len(laps) == 12, len(laps)
    boxes = {}
    for s in (OUT / 'boxes_depth.jsonl').read_text().splitlines():
        b = json.loads(s)
        boxes[(b['lap'], b['i'])] = b
    gm = gripper_mask(laps)
    Image.fromarray((gm * 255).astype(np.uint8)).save(OUT / 'gripper_mask.png')
    rows, counts = [], {}
    for r in laps:
        item, orient = r['item'], ORIENT_FIX.get(r['name'], r['orientation'])
        bl = CS.blocks(r['name'])
        for s in (SRC / r['path'] / 'frames.jsonl').read_text().splitlines():
            f = json.loads(s)
            deg = math.degrees(f['lap_rad'])
            split = 'excluded' if f['phase'] != 'orbit' else CS.label(deg % 360., bl)
            b = boxes.get((r['name'], f['i']))
            box = b['roi'] if b and b['ok'] else None
            gf = None
            if box:
                x, y, w, h = box
                gf = round(float(gm[y:y + h, x:x + w].mean()), 3)
            q = None if not box else ('transparent_partial' if item == 'pokeball_soda220_nolabel' else 'depth')
            row = dict(lap=r['name'], item=item, orientation=orient, label=f'{item}|{orient}',
                       orientation_original=r['orientation'],
                       orientation_fix_reason=FIX_REASON if r['name'] in ORIENT_FIX else None,
                       rgb=f"{r['path']}/rgb/{f['i']:06d}.png", depth=f"{r['path']}/depth/{f['i']:06d}.png",
                       i=f['i'], phase=f['phase'], angle_deg=round(deg, 2), split=split, blocks_deg=bl,
                       box=box, box_quality=q, box_fail=None if box else (b['reason'] if b else 'not_run'),
                       gripper_frac=gf, target_uv=f.get('target_uv'))
            rows.append(row)
            k = (row['label'], split, bool(box))
            counts[str(k)] = counts.get(str(k), 0) + 1
    p = OUT / f'index_{NAME}.jsonl'
    p.write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in rows))
    summary = dict(schema=f'orbit_train_index_{NAME}', laps=len(laps), frames=len(rows),
                   sha256=hashlib.sha256(p.read_bytes()).hexdigest(), orient_fix=ORIENT_FIX,
                   split_rule='capture_split.blocks 6x6 deg val, 5 deg gap, seed = lap folder name',
                   limitation='one lap per label, same room/carpet/gripper: same-run interpolation, not real performance',
                   counts=counts)
    (OUT / f'INDEX_{NAME}.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    print(summary['frames'], summary['sha256'][:8])


if __name__ == '__main__':
    main()
