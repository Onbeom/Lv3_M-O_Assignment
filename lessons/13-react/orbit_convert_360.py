#!/usr/bin/env python3
"""Lv3 CAMERA-640x360-01 C4: convert the reviewed orbit set (index v1c) from 640x480 to the 640x360 geometry.
Sources are only read (artifacts/orbit_real_v1, artifacts/orbit_train_v1). One run per output folder.

    python3 lessons/13-react/orbit_convert_360.py [--limit N --out-root DIR]   # default: the whole index, real folders

Why this mapping: 640x480 = centre 1440x1080 of the 1920x1080 sensor scaled 4/9; 640x360 = full sensor scaled 1/3.
Scaling 640x480 by .75 lands exactly on x 80..560, y 0..360 of a 640x360 frame (predicted K, real 640x360 K unmeasured).
Pixel convention: CORNER (x' = .75 x + 80, y' = .75 y); the centre convention would give .75 x + 79.875 (.13 px).
- colour: PIL BOX (area) resize to 480x360, pasted at x 80 on a grey (114,114,114) 640x360 canvas
- depth (uint16 mm): NEAREST resize to 480x360, pad 0 (= invalid)
- boxes [x, y, w, h] (box, box_auto, box_rev, box_v2) and target_uv: x' = .75 x + 80, y' = .75 y, w' = .75 w, h' = .75 h
  (rounded to integers, <= .5 px, as the pipelines slice with them; target_uv floats 0.01; None stays None)
- camera_info: fx, fy * .75; cx * .75 + 80; cy * .75; width 640 height 360; converted_from_640x480 true
- gripper_mask.png: NEAREST .75, pad 0 (not gripper)
Every converted file is listed in manifest.jsonl with the source path + SHA256 and the output SHA256.
The empty side bands do NOT exist in a real 640x360 frame: real 640x360 validation data = 0 frames.
"""
import argparse, hashlib, json, sys
from pathlib import Path

from PIL import Image

REPO = Path(__file__).resolve().parents[2]
SRC, TRAIN = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
S, OX, GREY = 0.75, 80, (114, 114, 114)
W2, H2 = 640, 360


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def box(b):
    return None if b is None else [int(round(S * b[0] + OX)), int(round(S * b[1])), int(round(S * b[2])), int(round(S * b[3]))]


def uv(p):
    return None if p is None else [round(S * p[0] + OX, 2), round(S * p[1], 2)]


def conv_rgb(src, dst):
    a = Image.open(src).convert('RGB')
    assert a.size == (640, 480), (src, a.size)
    c = Image.new('RGB', (W2, H2), GREY)
    c.paste(a.resize((480, 360), Image.BOX), (OX, 0))
    c.save(dst)


def conv_depth(src, dst):
    a = Image.open(src)
    assert a.size == (640, 480), (src, a.size)
    c = Image.new(a.mode, (W2, H2), 0)
    c.paste(a.resize((480, 360), Image.NEAREST), (OX, 0))
    c.save(dst)


def conv_info(src, dst):
    k = json.loads(Path(src).read_text())
    assert (k['width'], k['height']) == (640, 480)
    K = list(k['k'])
    K[0], K[4], K[2], K[5] = K[0] * S, K[4] * S, K[2] * S + OX, K[5] * S
    k.update(width=W2, height=H2, k=K, converted_from_640x480=True, conversion='corner convention x\'=.75x+80, y\'=.75y',
             source_sha256=sha(src))
    Path(dst).write_text(json.dumps(k))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--limit', type=int, default=0, help='first N index rows only (smoke test)')
    ap.add_argument('--out-root', default=str(REPO / 'artifacts'))
    a = ap.parse_args()
    root = Path(a.out_root)
    O, OT = root / 'orbit_real_v1_360', root / 'orbit_train_v1_360'
    O.mkdir(parents=True, exist_ok=False); OT.mkdir(parents=True, exist_ok=False)   # one run per folder
    R = [json.loads(x) for x in (TRAIN / 'index_v1c.jsonl').read_text().splitlines()]
    if a.limit:
        R = R[:a.limit]
    man = open(O / 'manifest.jsonl', 'w'); laps = set(); out_rows = []
    for r in R:
        for kind, fn in (('rgb', conv_rgb), ('depth', conv_depth)):
            s, d = SRC / r[kind], O / r[kind]
            d.parent.mkdir(parents=True, exist_ok=True)
            fn(s, d)
            man.write(json.dumps(dict(kind=kind, rel=r[kind], source_sha256=sha(s), output_sha256=sha(d),
                                      converted_from_640x480=True)) + '\n')
        laps.add(str(Path(r['rgb']).parent.parent))
        q = dict(r)
        for k in ('box', 'box_auto', 'box_rev'):
            if k in q:
                q[k] = box(q[k])
        if 'target_uv' in q:
            q['target_uv'] = uv(q['target_uv'])
        q['converted_from_640x480'] = True
        out_rows.append(q)
    for lap in sorted(laps):
        s, d = SRC / lap / 'camera_info.json', O / lap / 'camera_info.json'
        conv_info(s, d)
        man.write(json.dumps(dict(kind='camera_info', rel=f'{lap}/camera_info.json', source_sha256=sha(s),
                                  output_sha256=sha(d), converted_from_640x480=True)) + '\n')
    man.close()
    (OT / 'index_v1c_360.jsonl').write_text(''.join(json.dumps(q, ensure_ascii=False) + '\n' for q in out_rows))
    keep = {(r['lap'], r['i']) for r in R}
    with open(OT / 'boxes_v2_360.jsonl', 'w') as f:
        for x in (TRAIN / 'boxes_v2.jsonl').read_text().splitlines():
            b = json.loads(x)
            if (b['lap'], b['i']) in keep:
                b['box_v2'] = box(b.get('box_v2')); b['converted_from_640x480'] = True
                f.write(json.dumps(b) + '\n')
    m = Image.open(TRAIN / 'gripper_mask.png')
    c = Image.new(m.mode, (W2, H2), 0); c.paste(m.resize((480, 360), Image.NEAREST), (OX, 0)); c.save(OT / 'gripper_mask_360.png')
    info = dict(rows=len(out_rows), laps=len(laps), script_sha256=sha(__file__),
                index_source_sha256=sha(TRAIN / 'index_v1c.jsonl'), boxes_v2_source_sha256=sha(TRAIN / 'boxes_v2.jsonl'),
                gripper_mask_source_sha256=sha(TRAIN / 'gripper_mask.png'),
                index_out_sha256=sha(OT / 'index_v1c_360.jsonl'), manifest_sha256=sha(O / 'manifest.jsonl'),
                mapping=__doc__.split('\n\n')[1] if '\n\n' in __doc__ else '')
    (OT / 'CONVERT.json').write_text(json.dumps(info, indent=1, ensure_ascii=False))
    print(json.dumps({k: v for k, v in info.items() if k != 'mapping'}, indent=1))


if __name__ == '__main__':
    sys.exit(main())
