#!/usr/bin/env python3
"""Export the existing rooms world at its native resolution without importing ROS."""
import argparse
import ast
from collections import deque
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / 'lidar_explore_mock.py'
FOOTPRINT = np.array([[-.205, -.16], [.125, -.16], [.125, .16], [-.205, .16]])
GOALS = [(4., 2.05, 0.), (4., 3., 1.57), (2.5, 4.2, 1.57)]


def load_rooms(source=SOURCE, door=.9):
    tree = ast.parse(Path(source).read_text())
    nodes = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'make_world']
    assignments = [n for n in tree.body if isinstance(n, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == 'RES' for t in n.targets)]
    if len(nodes) != 1 or len(assignments) != 1:
        raise ValueError('world source layout changed')
    ns = {'np': np}
    exec(compile(ast.Module(body=assignments + nodes, type_ignores=[]), str(source), 'exec'), ns)
    grid, start = ns['make_world']('rooms', door)
    return grid, float(ns['RES']), start


def cell(x, y, resolution):
    return math.floor(y / resolution), math.floor(x / resolution)


def center(row, col, resolution):
    return (col + .5) * resolution, (row + .5) * resolution


def polygon(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return FOOTPRINT @ np.array([[c, s], [-s, c]]) + [x, y]


def separated(a, b):
    for p in (a, b):
        for e in np.roll(p, -1, axis=0) - p:
            axis = np.array([-e[1], e[0]])
            aa, bb = a @ axis, b @ axis
            if aa.max() < bb.min() or bb.max() < aa.min():
                return True
    return False


def point_segment(p, a, b):
    v = b - a
    return np.linalg.norm(p - (a + np.clip(np.dot(p - a, v) / np.dot(v, v), 0, 1) * v))


def polygon_distance(a, b):
    if not separated(a, b):
        return 0.
    return min(float(point_segment(p, q, r)) for src, dst in ((a, b), (b, a))
               for p in src for q, r in zip(dst, np.roll(dst, -1, axis=0)))


def clearance(grid, resolution, pose, cap=.8):
    """Exact rectangle/cell-box distance within cap; return cap if no nearer obstacle.

    Outside the raster is occupied. Grid quantization is part of the world model.
    This bounds sampled poses, not the continuous swept path between samples.
    """
    body = polygon(pose)
    h, w = grid.shape
    if (body[:, 0].min() <= 0 or body[:, 1].min() <= 0
            or body[:, 0].max() >= w * resolution or body[:, 1].max() >= h * resolution):
        return 0.
    best = min(cap, body[:, 0].min(), body[:, 1].min(),
               w * resolution - body[:, 0].max(), h * resolution - body[:, 1].max())
    lo = np.floor((body.min(axis=0) - cap) / resolution).astype(int)
    hi = np.ceil((body.max(axis=0) + cap) / resolution).astype(int)
    r0, c0 = max(0, lo[1]), max(0, lo[0])
    r1, c1 = min(h, hi[1] + 1), min(w, hi[0] + 1)
    rows, cols = np.nonzero(grid[r0:r1, c0:c1])
    # Discard boxes whose AABB lower bound cannot improve the current result.
    for row, col in zip(rows + r0, cols + c0):
        xy = np.array([col, row]) * resolution
        lower = np.maximum(np.maximum(body.min(axis=0) - xy - resolution,
                                      xy - body.max(axis=0)), 0.)
        if np.linalg.norm(lower) > best:
            continue
        box = xy + resolution * np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
        best = min(best, polygon_distance(body, box))
        if best == 0:
            return 0.
    return float(best)


def validate(grid, resolution, start, goals=GOALS):
    if resolution != .02 or grid.shape != (250, 300):
        raise ValueError('rooms geometry/resolution changed')
    for pose in [start, *goals]:
        if not np.isfinite(pose).all() or clearance(grid, resolution, pose) <= 0:
            raise ValueError(f'footprint collision: {pose}')
    # Conservative orientation-independent connectivity: circumscribed disk + cell diagonal.
    radius = float(np.linalg.norm(FOOTPRINT, axis=1).max())
    free = distance_transform_edt(~grid) * resolution > radius + math.sqrt(2) * resolution
    seed = cell(*start[:2], resolution)
    if not free[seed]:
        raise ValueError('start not in conservative free space')
    seen, queue = {seed}, deque([seed])
    while queue:
        r, c = queue.popleft()
        for rr, cc in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
            if 0 <= rr < len(grid) and 0 <= cc < grid.shape[1] and free[rr,cc] and (rr,cc) not in seen:
                seen.add((rr,cc)); queue.append((rr,cc))
    if any(cell(*p[:2], resolution) not in seen for p in goals):
        raise ValueError('goal disconnected in conservative free space')
    # Known partition wall, empty door, outer boundary coordinates at native grid.
    for x, y, occupied in [(3.42,1.,True),(3.42,2.05,False),(.01,2.,True),(5.99,2.,True)]:
        if bool(grid[cell(x,y,resolution)]) != occupied:
            raise ValueError('wall/door coordinate mismatch')
    return {'resolution': resolution, 'shape': list(grid.shape), 'extent_m':[6.,5.],
            'origin':[0.,0.,0.], 'start':list(start), 'goals':goals,
            'connectivity':'conservative circumscribed disk, 4-neighbor',
            'world_source_sha256':hashlib.sha256(SOURCE.read_bytes()).hexdigest()}


def write_map(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    grid, res, start = load_rooms()
    report = validate(grid, res, start)
    pixels = np.where(grid, 0, 254).astype(np.uint8)[::-1]
    (out/'rooms.pgm').write_bytes(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()+pixels.tobytes())
    (out/'rooms.yaml').write_text(yaml.safe_dump(dict(image='rooms.pgm',mode='trinary',resolution=res,
        origin=[0.,0.,0.],negate=0,occupied_thresh=.65,free_thresh=.25)))
    np.save(out/'collision_grid.npy',grid)
    (out/'map_validation.json').write_text(json.dumps(report,indent=2))
    return report

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('out')
    print(json.dumps(write_map(p.parse_args().out),indent=2))
