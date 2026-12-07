#!/usr/bin/env python3
"""Automatic first-guess boxes v2 for the real orbit index (user reviews and corrects them in orbit_box_review.py).

box_v2 = union of the depth box (orbit_auto_roi, may be cut near the gripper / transparent body) and the colour
components that touch it (saturated or brighter than the carpet median, gripper mask dilated 12 px excluded).
If the depth box failed, the seed is a window around target_uv (odom projection, not a truth).
These are NOT labels until the user has reviewed them.
    python3 lessons/13-react/orbit_box_v2.py   -> artifacts/orbit_train_v1/boxes_v2.jsonl
"""
import json
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage as ndi

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
GMD = ndi.binary_dilation(np.asarray(Image.open(D / 'gripper_mask.png')) > 0, iterations=12)


def box_v2(rgb, dbox, uv):
    a = np.asarray(rgb.convert('RGB')).astype(np.float32)
    hsv = np.asarray(rgb.convert('HSV')).astype(np.float32)
    lum = a.mean(2)
    cl = np.median(lum[~GMD])
    m = (((hsv[..., 1] > 85) & (hsv[..., 2] > 70)) | (lum > cl + 45)) & ~GMD
    m = ndi.binary_closing(ndi.binary_opening(m, iterations=1), iterations=3)
    lab, _ = ndi.label(m)
    if dbox:
        x, y, w, h = dbox
        seed = (x - 25, y - 25, x + w + 25, y + h + 25)
    else:
        cx, cy = uv
        seed = (cx - 60, cy - 80, cx + 60, cy + 60)
    keep = np.zeros_like(m)
    for k, sl in enumerate(ndi.find_objects(lab), 1):
        if sl is None:
            continue
        n = int((lab[sl] == k).sum())
        ys, xs = sl
        if 40 <= n <= 40000 and xs.start < seed[2] and xs.stop > seed[0] and ys.start < seed[3] and ys.stop > seed[1]:
            keep |= lab == k
    pts = []
    ys, xs = np.nonzero(keep)
    if len(xs):
        pts += [(xs.min(), ys.min()), (xs.max() + 1, ys.max() + 1)]
    if dbox:
        pts += [(dbox[0], dbox[1]), (dbox[0] + dbox[2], dbox[1] + dbox[3])]
    if not pts:
        return None, 'none'
    P = np.array(pts)
    x0, y0 = P.min(0)
    x1, y1 = P.max(0)
    src = 'depth+colour' if dbox and len(xs) else ('depth' if dbox else 'colour_at_target_uv')
    return [int(x0), int(y0), int(x1 - x0), int(y1 - y0)], src


def main():
    R = [json.loads(x) for x in (D / 'index_v1b.jsonl').read_text().splitlines()]
    with open(D / 'boxes_v2.jsonl', 'w') as f:
        for r in R:
            b, src = box_v2(Image.open(SRC / r['rgb']), r['box'], r['target_uv'])
            f.write(json.dumps(dict(lap=r['lap'], i=r['i'], box_v2=b, src=src)) + '\n')
    print(len(R))


if __name__ == '__main__':
    main()
