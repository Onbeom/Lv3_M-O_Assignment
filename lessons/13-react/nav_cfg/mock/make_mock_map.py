# 모의 세계(lidar_explore_mock)의 정답 지도(.pgm/.yaml, 0.05 m, 원점 = 세계 원점).
#   python3 make_mock_map.py <출력 이름> [--world rooms|project3] [--door 0.9] [--obstacle none|bypass|blocking]
#                            [--layer vis|col]
#   --layer vis(기본): 라이다에 보이는 것만(= SLAM 지도 흉내, project3에선 받침대·수거함 앞 턱이 빠짐)
#   --layer col      : 부딪히는 것 전부(받침대·수거함까지 지도에 넣은 경우)
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from lidar_explore_mock import make_world, make_world_p3, RES  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--world', choices=['rooms', 'project3'], default='rooms')
ap.add_argument('--door', type=float, default=0.9)
ap.add_argument('--obstacle', default='none')
ap.add_argument('--layer', choices=['vis', 'col'], default='vis')
a = ap.parse_args()

if a.world == 'project3':
    vis, col, start = make_world_p3(a.obstacle)
    g = vis if a.layer == 'vis' else col
else:
    g, start = make_world('rooms', a.door)
k = int(round(0.05 / RES))
H, W = g.shape
h2, w2 = int(np.ceil(H / k)), int(np.ceil(W / k))
pad = np.zeros((h2 * k, w2 * k), bool)
pad[:H, :W] = g
occ = pad.reshape(h2, k, w2, k).any(axis=(1, 3))   # 0.05 m 칸에 장애물 하나라도 있으면 장애물
img = np.where(occ, 0, 254).astype(np.uint8)[::-1]  # pgm 첫 줄 = 위쪽(y 큰 쪽)
with open(a.out + '.pgm', 'wb') as f:
    f.write(f'P5\n{w2} {h2}\n255\n'.encode())
    f.write(img.tobytes())
with open(a.out + '.yaml', 'w') as f:
    f.write(f'image: {os.path.basename(a.out)}.pgm\nmode: trinary\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
print('map', a.out, a.world, a.layer, w2, h2, 'start', start)
