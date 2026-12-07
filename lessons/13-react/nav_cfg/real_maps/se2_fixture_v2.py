#!/usr/bin/env python3
"""L3-26 C: native-map SE2 fixture v2 (pure calculation; no ROS, no device, no operational output).

Layout from p3_layout_nominal_v1.json, rasters from artifacts/p3_maps_v1 (unknown = blocked), envelopes from
se2_envelope.py. Convex-polygon envelopes vs cell squares / layout polygons by separating axes (conservative pad).
Zone states (Lv3 C2): keepout -> observed only if whole zone seen AND exactly one object AND observation within TTL;
expired observation reverts to keepout (fail-closed); cleared only by a new observation after the pick.
Every result carries operational=False. Run: python3 se2_fixture_v2.py MAPS_DIR ENVELOPE_JSON OUT_DIR
"""
import argparse
import hashlib
import heapq
import itertools
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from PIL import Image
import yaml

HERE = Path(__file__).resolve().parent
LESSON = HERE.parents[1]
LAYOUT_PATH = HERE / 'p3_layout_nominal_v1.json'
PAD = .01                      # Lv3 C4: same outer pad as v1
TTL_S = 30.                    # Lv3 C2: pre-registered, same as verified_carry evidence_ttl
OBS_MARGINS = (.05, .08)       # Lv3 C1: both reported, none adopted here
BEARING_TOL = .20
V_LIN, V_ANG = .08, .20        # m/s, rad/s (AGENTS speed rule) for the virtual clock
GRASP_Z = .03
DROP_Z = .195 + .05
RANDOM_ROUNDS = 30
RANDOM_SEED = 20261204


# ---------------------------------------------------------------- geometry
def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def to_layout(xy, fit):
    return np.asarray(xy, float) @ rot(math.radians(fit['deg'])).T + [fit['dx'], fit['dy']]


def to_map(xy, fit):
    return (np.asarray(xy, float) - [fit['dx'], fit['dy']]) @ rot(math.radians(fit['deg']))


def place(poly, x, y, yaw):
    return np.asarray(poly, float) @ rot(yaw).T + [x, y]


def rect_poly(cx, cy, hx, hy, yaw=0.):
    return place([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], cx, cy, yaw)


def normals(poly):
    e = np.roll(poly, -1, axis=0) - poly
    n = np.stack([-e[:, 1], e[:, 0]], 1)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    return n


def poly_hits_squares(poly, centres, half, pad):
    """True if poly (+pad, conservative) intersects any axis-aligned square (centre, half)."""
    if not len(centres):
        return False
    axes = np.vstack([[[1., 0.], [0., 1.]], normals(poly)])
    pp = poly @ axes.T                                  # (nv, na)
    pmin, pmax = pp.min(0) - pad, pp.max(0) + pad
    cp = centres @ axes.T                               # (nc, na)
    r = half * (np.abs(axes[:, 0]) + np.abs(axes[:, 1]))
    overlap = (cp + r >= pmin) & (cp - r <= pmax)
    return bool(np.any(np.all(overlap, axis=1)))


def poly_hits_poly(a, b, pad):
    axes = np.vstack([normals(a), normals(b)])
    pa, pb = a @ axes.T, b @ axes.T
    return bool(np.all((pa.max(0) + pad >= pb.min(0)) & (pb.max(0) + pad >= pa.min(0))))


def point_in_convex(poly, pts):
    pts = np.atleast_2d(pts); ok = np.ones(len(pts), bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        ok &= (b[0] - a[0]) * (pts[:, 1] - a[1]) - (b[1] - a[1]) * (pts[:, 0] - a[0]) >= -1e-12
    return ok


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def seg_dist(p, a, b):
    p, a, b = (np.asarray(v, float) for v in (p, a, b)); d = b - a
    t = np.clip(np.dot(p - a, d) / np.dot(d, d), 0, 1) if np.dot(d, d) > 0 else 0.
    return float(np.linalg.norm(p - (a + t * d)))


def poly_dist(a, b):
    """Euclidean distance between two convex polygons (0 if overlapping)."""
    if poly_hits_poly(np.asarray(a), np.asarray(b), 0.):
        return 0.
    d = math.inf
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for q0, q1 in zip(Q, np.roll(Q, -1, axis=0)):
                d = min(d, seg_dist(p, q0, q1))
    return d


# ---------------------------------------------------------------- zone states (Lv3 C2)
def zone_state(observation, now, ttl=TTL_S):
    """observation: None or dict(whole_zone_seen, object_count, stamp, cleared_after_pick, object=...).
    Returns 'keepout' | 'observed' | 'cleared'. Flags must be the bool True; anything else fails closed."""
    if observation is None:
        return 'keepout'
    stamp = observation.get('stamp')
    if not isinstance(stamp, (int, float)) or isinstance(stamp, bool) or not math.isfinite(stamp) or not math.isfinite(now):
        return 'keepout'
    if not 0 <= now - stamp <= ttl:
        return 'keepout'                                 # expired or future -> keepout
    if observation.get('whole_zone_seen') is not True:
        return 'keepout'
    count = observation.get('object_count')
    if observation.get('cleared_after_pick') is True:
        return 'cleared' if (isinstance(count, int) and not isinstance(count, bool) and count == 0) else 'keepout'
    if not isinstance(count, int) or isinstance(count, bool) or count != 1:
        return 'keepout'
    return 'observed'


def item_poly(layout, item, posture, cx, cy, yaw, margin):
    spec = layout['items'][item][posture]
    if spec['shape'] == 'circle':
        h = spec['d'] / 2 + margin
        return rect_poly(cx, cy, h, h, 0.)              # square containing the inflated circle
    hx, hy = spec['xy'][0] / 2 + margin, spec['xy'][1] / 2 + margin
    return rect_poly(cx, cy, hx, hy, yaw)


def item_fits_zone(layout, item, posture, zone, cx, cy, yaw):
    z = layout['zones'][zone]; zc = z['centre']; hz = z['half']
    p = item_poly(layout, item, posture, cx, cy, yaw, 0.)
    return bool(np.all(np.abs(p[:, 0] - zc[0]) <= hz[0] + 1e-9) and np.all(np.abs(p[:, 1] - zc[1]) <= hz[1] + 1e-9))


def scenario_objects(layout, states, margin):
    """states: zone -> ('keepout',) | ('observed', item, posture, cx, cy, yaw) | ('cleared',). Layout-frame polygons."""
    out = []; pad = layout['zone_keepout_pad_m']
    for zname, st in states.items():
        z = layout['zones'][zname]
        if st[0] == 'keepout':
            out.append(('zone:' + zname, rect_poly(*z['centre'], z['half'][0] + pad, z['half'][1] + pad)))
        elif st[0] == 'observed':
            out.append(('item:' + zname, item_poly(layout, st[1], st[2], st[3], st[4], st[5], margin)))
        elif st[0] != 'cleared':
            raise ValueError('unknown zone state')
    bx, by = layout['bin_size']['used_xy']
    for b, spec in layout['bins'].items():
        out.append(('bin:' + b, rect_poly(*spec['centre'], bx / 2, by / 2)))
    return out


# ---------------------------------------------------------------- map
def load_map(maps_dir, letter):
    meta = yaml.safe_load((Path(maps_dir) / f'p3_{letter}.yaml').read_text())
    if meta['mode'] != 'trinary' or meta['negate'] != 0 or meta['origin'][2] != 0:
        raise ValueError('unsupported map contract')
    with Image.open(Path(maps_dir) / meta['image']) as im:
        px = np.asarray(im)
    occ = 1. - px.astype(float) / 255.
    blocked = np.flipud(occ > meta['free_thresh'])        # unknown and occupied blocked, ROS bottom-left
    raw = np.flipud(px)
    return meta, blocked, raw


class World:
    def __init__(self, meta, blocked, envelope, layout_objects_map, headings=16):
        self.meta = meta; self.blocked = blocked; self.res = float(meta['resolution']); self.origin = np.array(meta['origin'][:2], float)
        self.h, self.w = blocked.shape; self.env = np.asarray(envelope, float)
        self.rmax = float(np.max(np.linalg.norm(self.env, axis=1)))
        self.objs = [(n, np.asarray(p, float), np.asarray(p, float).mean(0), float(np.max(np.linalg.norm(np.asarray(p) - np.asarray(p).mean(0), axis=1)))) for n, p in layout_objects_map]
        self.integral = np.pad(blocked.astype(np.int32).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
        if headings == 16:
            steps = [(1, 0), (2, 1), (1, 1), (1, 2)]
        elif headings == 8:
            steps = [(1, 0), (1, 1)]
        else:
            raise ValueError('8 or 16 headings')
        dirs = []
        for k in range(4):
            for sx, sy in steps:
                v = (sx, sy)
                for _ in range(k):
                    v = (-v[1], v[0])
                dirs.append(v)
        self.dirs = dirs; self.angles = [math.atan2(d[1], d[0]) for d in dirs]; self.n_h = len(dirs)
        self.raster_cache = {}; self.cache = {}

    def cell_xy(self, ix, iy):
        return self.origin + (np.array([ix, iy]) + .5) * self.res

    def pose(self, s):
        x, y = self.cell_xy(s[0], s[1]); return (float(x), float(y), self.angles[s[2]])

    def raster_hit(self, poly, pad):
        lo = np.floor((poly.min(0) - pad - self.origin) / self.res).astype(int)
        hi = np.floor((poly.max(0) + pad - self.origin) / self.res).astype(int)
        if lo[0] < 0 or lo[1] < 0 or hi[0] >= self.w or hi[1] >= self.h:
            return True
        I = self.integral
        if I[hi[1] + 1, hi[0] + 1] - I[lo[1], hi[0] + 1] - I[hi[1] + 1, lo[0]] + I[lo[1], lo[0]] == 0:
            return False
        yy, xx = np.nonzero(self.blocked[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1])
        centres = self.origin + (np.stack([xx + lo[0], yy + lo[1]], 1) + .5) * self.res
        return poly_hits_squares(poly, centres, self.res / 2, pad)

    def collides(self, x, y, yaw, pad, objects=True):
        key = (round(x, 6), round(y, 6), round(yaw, 6), round(pad, 6))
        poly = place(self.env, x, y, yaw)
        hit = self.raster_cache.get(key)
        if hit is None:
            hit = self.raster_hit(poly, pad); self.raster_cache[key] = hit
        if hit or not objects:
            return hit
        for _, op, oc, orad in self.objs:
            if math.hypot(oc[0] - x, oc[1] - y) > self.rmax + orad + pad:
                continue
            if poly_hits_poly(poly, op, pad):
                return True
        return False

    def collides_named(self, x, y, yaw, pad):
        poly = place(self.env, x, y, yaw)
        return [n for n, op, _, _ in self.objs if poly_hits_poly(poly, op, pad)]

    def edge_samples(self, a, b):
        p, q = self.pose(a), self.pose(b)
        d = math.hypot(q[0] - p[0], q[1] - p[1]); da = wrap(q[2] - p[2])
        n = max(1, math.ceil(d / .02), math.ceil(abs(da) / math.radians(5)))
        margin = PAD + d / (2 * n) + self.rmax * abs(da) / (2 * n)
        return [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n, p[2] + da * i / n) for i in range(n + 1)], margin

    def edge_clear(self, a, b):
        key = (a, b) if a <= b else (b, a)
        v = self.cache.get(key)
        if v is None:
            samples, margin = self.edge_samples(a, b)
            v = not any(self.collides(x, y, t, margin) for x, y, t in samples); self.cache[key] = v
        return v

    def neighbours(self, s):
        x, y, h = s; dx, dy = self.dirs[h]; n = self.n_h
        out = [((x, y, (h + 1) % n), .08 * abs(wrap(self.angles[(h + 1) % n] - self.angles[h])) / (math.pi / 4)),
               ((x, y, (h - 1) % n), .08 * abs(wrap(self.angles[(h - 1) % n] - self.angles[h])) / (math.pi / 4)),
               ((x + dx, y + dy, h), math.hypot(dx, dy) * self.res),
               ((x - dx, y - dy, h), 1.4 * math.hypot(dx, dy) * self.res)]
        return [(t, c) for t, c in out if 0 <= t[0] < self.w and 0 <= t[1] < self.h]

    def start_state(self, start_map_xy, yaw):
        ix, iy = np.floor((np.asarray(start_map_xy) - self.origin) / self.res).astype(int)
        h = min(range(self.n_h), key=lambda k: abs(wrap(self.angles[k] - yaw)))
        return (int(ix), int(iy), h)

    def dijkstra(self, start, max_states=200000):
        p = self.pose(start)
        if self.collides(*p, PAD):
            return {}, {}, 'start_blocked:' + ','.join(self.collides_named(*p, PAD) or ['raster'])
        cost = {start: 0.}; parent = {}; heap = [(0., start)]; done = set()
        while heap:
            g, s = heapq.heappop(heap)
            if s in done:
                continue
            done.add(s)
            if len(done) > max_states:
                return cost, parent, 'budget'
            for t, c in self.neighbours(s):
                ng = g + c
                if ng < cost.get(t, math.inf) and self.edge_clear(s, t):
                    cost[t] = ng; parent[t] = s; heapq.heappush(heap, (ng, t))
        return {s: cost[s] for s in done}, parent, 'ok'


def trace(parent, s):
    out = [s]
    while s in parent:
        s = parent[s]; out.append(s)
    return out[::-1]


# ---------------------------------------------------------------- reach lookup (nominal, approach_r6)
_REACH = None


def reach_table():
    global _REACH
    if _REACH is None:
        sys.path.insert(0, str(LESSON))
        import approach_r6 as A
        xs = np.round(np.arange(-.10, .61, .01), 3); ys = np.round(np.arange(-.45, .451, .01), 3)
        grasp = {(x, y): A.reachable_nominal((x, y, GRASP_Z)) for x in xs for y in ys}
        drop = {(x, y): A.reachable_nominal((x, y, DROP_Z)) for x in xs for y in ys}
        _REACH = (grasp, drop, A.LINK1_IN_BASE)
    return _REACH


def reachable(table, bx, by):
    return table.get((round(round(bx / .01) * .01, 3), round(round(by / .01) * .01, 3)), False)


# ---------------------------------------------------------------- goals
def base_frame(pt, pose):
    x, y, t = pose; d = np.asarray(pt) - [x, y]
    return d @ rot(t)                                    # map -> base


_FLOOR = None


def floor_base():
    global _FLOOR
    if _FLOOR is None:
        _FLOOR = floor_polygon()[0]
    return _FLOOR


def zone_observe_eval(world, layout, fit, zone, pose):
    """Whole zone (4 corners + centre) inside the nominal drive-pose camera floor polygon (camera flags assumed)."""
    zc = np.array(layout['zones'][zone]['centre']); hz = layout['zones'][zone]['half']
    pts = [to_map(zc + [hz[0] * u, hz[1] * v], fit) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1), (0, 0))]
    b = np.array([base_frame(p, pose) for p in pts])
    return True if point_in_convex(floor_base(), b).all() else None


def zone_grasp_eval(world, layout, fit, zone, pose, item_xy):
    """Nominal R6 reach (approach_r6.reachable_nominal, z=.03) of the item centre (observed) or zone centre."""
    grasp, _, _ = reach_table()
    c_map = to_map(np.asarray(item_xy, float), fit)
    bearing = math.atan2(c_map[1] - pose[1], c_map[0] - pose[0])
    if abs(wrap(bearing - pose[2])) > BEARING_TOL:
        return None
    b = base_frame(c_map, pose)
    if not reachable(grasp, *b):
        return None
    zc = np.array(layout['zones'][zone]['centre']); hz = layout['zones'][zone]['half']
    pts = [to_map(zc + [hz[0] * u, hz[1] * v], fit) for u in np.linspace(-1, 1, 5) for v in np.linspace(-1, 1, 5)]
    return float(np.mean([reachable(grasp, *base_frame(p, pose)) for p in pts]))


def bin_goal_eval(world, layout, fit, binname, pose):
    _, drop, link1 = reach_table()
    bc = np.array(layout['bins'][binname]['centre']); bx, by = layout['bin_size']['used_xy']
    lay_yaw = pose[2] + math.radians(fit['deg'])
    if abs(wrap(lay_yaw - 0.)) > BEARING_TOL:            # entrance faces -X: robot must face +X
        return None
    lp = to_layout([pose[0], pose[1]], fit)
    front = lp + .125 * np.array([math.cos(lay_yaw), math.sin(lay_yaw)])
    if abs(lp[1] - bc[1]) > .06:
        return None
    gap = (bc[0] - bx / 2) - front[0]
    if not 0. <= gap <= .12:
        return None
    b = base_frame(to_map(bc, fit), pose)
    j1 = math.hypot(b[0] - link1[0], b[1] - link1[1])
    return dict(front_gap_m=float(gap), joint1_to_bin_centre_m=float(j1), drop_reach_nominal=bool(reachable(drop, *b)))


ZONES = ('T1', 'T2', 'T3')
GOALS = tuple(f'{z}_observe' for z in ZONES) + tuple(f'{z}_grasp' for z in ZONES) + ('can', 'pet', 'pack')


def evaluate(world, layout, fit, cost, states=None):
    """For each goal: found, best (lowest-cost) reached state, extra info."""
    res = {}
    for g in GOALS:
        best = None; zone = g.split('_')[0]
        if g.endswith('_grasp'):
            st = (states or {}).get(zone, ('keepout',))
            if st[0] == 'cleared':
                res[g] = dict(path_found=False, reason='zone_cleared_no_item'); continue
            item_xy = st[3:5] if st[0] == 'observed' else layout['zones'][zone]['centre']
        for s, c in cost.items():
            if best is not None and c >= best[1]:
                continue
            pose = world.pose(s)
            if g.endswith('_observe'):
                v = zone_observe_eval(world, layout, fit, zone, pose)
            elif g.endswith('_grasp'):
                v = zone_grasp_eval(world, layout, fit, zone, pose, item_xy)
            else:
                v = bin_goal_eval(world, layout, fit, g, pose)
            if v is not None:
                best = (s, c, v)
        if best is None:
            res[g] = dict(path_found=False)
        else:
            v = best[2]
            info = {} if v is True else (dict(zone_reach_fraction=v) if isinstance(v, float) else v)
            res[g] = dict(path_found=True, cost=round(best[1], 4), state=list(best[0]), pose_map=[round(x, 4) for x in world.pose(best[0])], **info)
    return res


# ---------------------------------------------------------------- scenarios
def centre_states(layout, standing=True):
    return {z: ('observed', it, 'standing' if standing else 'lying', *layout['zones'][z]['centre'], 0.)
            for z, it in layout['centre_assignment'].items()}


def scenario_defs(layout):
    S = {'S0_all_keepout': {z: ('keepout',) for z in layout['zones']},
         'S1c_observed_centre': centre_states(layout)}
    for z in layout['zones']:
        st = centre_states(layout); st[z] = ('cleared',)
        S[f'S2_{z}_cleared'] = st
    return S


def random_round(layout, rng):
    zones = sorted(layout['zones']); items = sorted(layout['items']); perm = rng.permutation(len(items))
    st = {}
    for z, k in zip(zones, perm):
        it = items[k]
        for _ in range(1000):
            posture = 'standing' if rng.random() < .5 else 'lying'
            yaw = float(rng.uniform(0, math.pi))
            zc = layout['zones'][z]['centre']; hz = layout['zones'][z]['half']
            cx, cy = float(rng.uniform(zc[0] - hz[0], zc[0] + hz[0])), float(rng.uniform(zc[1] - hz[1], zc[1] + hz[1]))
            if item_fits_zone(layout, it, posture, z, cx, cy, yaw):
                st[z] = ('observed', it, posture, cx, cy, yaw); break
        else:
            raise RuntimeError('could not place item')
    return st


def perturbations(level):
    if level is None:
        return [(0., 0., 0.)]
    d, a = level['dxy_m'], level['ddeg']
    return list(itertools.product((-d, 0., d), (-d, 0., d), (-a, 0., a)))


def perturbed_fit(fit, p):
    return dict(deg=fit['deg'] + p[2], dx=fit['dx'] + p[0], dy=fit['dy'] + p[1])


def layout_to_map_objects(objs, fit):
    return [(n, to_map(p, fit)) for n, p in objs]


_MAPS = {}


def _map(maps_dir, letter):
    k = (maps_dir, letter)
    if k not in _MAPS:
        _MAPS[k] = load_map(maps_dir, letter)
    return _MAPS[k]


def run_job(job):
    """job: dict(maps_dir, letter, envelope(list), env_name, states, margin, pert, headings, keep_trace)."""
    layout = json.loads(LAYOUT_PATH.read_text())
    meta, blocked, _ = _map(job['maps_dir'], job['letter'])
    fit = perturbed_fit(layout['fits'][job['letter']], job['pert'])
    objs = layout_to_map_objects(scenario_objects(layout, job['states'], job['margin']), fit)
    world = World(meta, blocked, job['envelope'], objs, job.get('headings', 16))
    sx, sy, syaw = layout['start']
    start = world.start_state(to_map([sx, sy], fit), syaw - math.radians(fit['deg']))
    cost, parent, status = world.dijkstra(start)
    res = evaluate(world, layout, fit, cost, job['states']) if cost else {g: dict(path_found=False) for g in GOALS}
    out = dict(letter=job['letter'], env=job['env_name'], scenario=job['scenario'], margin=job['margin'], pert=list(job['pert']),
               headings=world.n_h, search=status, reached_states=len(cost), goals=res)
    if job.get('keep_trace'):
        out['traces'] = {g: [list(world.pose(s)) for s in trace(parent, tuple(r['state']))] for g, r in res.items() if r['path_found']}
        out['trace_states'] = {g: [list(s) for s in trace(parent, tuple(r['state']))] for g, r in res.items() if r['path_found']}
        out['start_state'] = list(start)
    return out


# ---------------------------------------------------------------- gaps
def nominal_gap_table(layout):
    pad = layout['zone_keepout_pad_m']; objs = {}
    for z, v in layout['zones'].items():
        objs[z] = rect_poly(*v['centre'], *v['half'])
    bx, by = layout['bin_size']['used_xy']
    for b, v in layout['bins'].items():
        objs['bin_' + b] = rect_poly(*v['centre'], bx / 2, by / 2)
    for w, (a, b) in layout['walls'].items():
        a, b = np.array(a), np.array(b); d = (b - a) / np.linalg.norm(b - a); n = np.array([-d[1], d[0]]) * 1e-4
        objs['wall_' + w] = np.array([a - n, b - n, b + n, a + n])
    rows = []
    for a, b in itertools.combinations(sorted(objs), 2):
        if a.startswith('wall_') and b.startswith('wall_'):
            continue
        g = poly_dist(objs[a], objs[b])
        if g < .6:
            zones = sum(n in layout['zones'] for n in (a, b))
            rows.append(dict(a=a, b=b, gap_m=round(g, 4), gap_with_keepout_pad_m=round(g - pad * zones, 4)))
    return sorted(rows, key=lambda r: r['gap_m'])


def map_gap_table(maps_dir, layout):
    """Raster-measured: for the barrier gaps, nearest blocked cell (square) to each layout object, per map, nominal fit."""
    rows = []
    for letter in 'ABC':
        meta, blocked, _ = _map(maps_dir, letter); fit = layout['fits'][letter]
        yy, xx = np.nonzero(blocked); res = float(meta['resolution'])
        cells = np.array(meta['origin'][:2]) + (np.stack([xx, yy], 1) + .5) * res
        lay = to_layout(cells, fit)
        for z, v in layout['zones'].items():
            zc = np.array(v['centre']); hz = np.array(v['half'])
            dx = np.maximum(np.abs(lay[:, 0] - zc[0]) - hz[0] - res / 2, 0); dy = np.maximum(np.abs(lay[:, 1] - zc[1]) - hz[1] - res / 2, 0)
            d = np.hypot(dx, dy); k = int(np.argmin(d))
            rows.append(dict(map=letter, zone=z, nearest_blocked_cell_gap_m=round(float(d[k]), 4), at_layout=[round(float(v), 3) for v in lay[k]]))
    return rows


# ---------------------------------------------------------------- bins
def bin_registration(maps_dir, layout):
    out = []
    bx, by = layout['bin_size']['used_xy']
    for letter in 'ABC':
        meta, blocked, raw = _map(maps_dir, letter)
        for level in (None, layout['fit_perturbations']['robust_03'], layout['fit_perturbations']['robust_05']):
            for p in perturbations(level) if level else [(0., 0., 0.)]:
                fit = perturbed_fit(layout['fits'][letter], p)
                for b, spec in layout['bins'].items():
                    poly = to_map(rect_poly(*spec['centre'], bx / 2, by / 2), fit)
                    res = float(meta['resolution']); origin = np.array(meta['origin'][:2])
                    lo = np.floor((poly.min(0) - origin) / res).astype(int); hi = np.floor((poly.max(0) - origin) / res).astype(int)
                    occ = unk = free = 0
                    for iy in range(max(lo[1], 0), min(hi[1], raw.shape[0] - 1) + 1):
                        for ix in range(max(lo[0], 0), min(hi[0], raw.shape[1] - 1) + 1):
                            c = origin + (np.array([ix, iy]) + .5) * res
                            if not poly_hits_squares(poly, c[None], res / 2, 0.):
                                continue
                            v = raw[iy, ix]
                            occ += v == 0; unk += v == 205; free += v == 254
                    out.append(dict(map=letter, bin=b, level='nominal' if level is None else ('robust_03' if level['dxy_m'] == .03 else 'robust_05'),
                                    pert=list(p), cells_occupied=int(occ), cells_unknown=int(unk), cells_free=int(free)))
    summary = {}
    for r in out:
        k = (r['map'], r['bin'])
        s = summary.setdefault(k, dict(map=r['map'], bin=r['bin'], max_occupied=0, max_unknown=0, nominal_occupied=None))
        s['max_occupied'] = max(s['max_occupied'], r['cells_occupied']); s['max_unknown'] = max(s['max_unknown'], r['cells_unknown'])
        if r['level'] == 'nominal':
            s['nominal_occupied'] = r['cells_occupied']
    gaps = {}
    names = sorted(layout['bins']); cy = {b: layout['bins'][b]['centre'][1] for b in names}
    for a, b in zip(sorted(names, key=cy.get), sorted(names, key=cy.get)[1:]):
        gaps[f'{a}-{b}'] = round(abs(cy[b] - cy[a]) - by, 4)
    east = [w for w in layout['walls'] if w == 'E'][0]
    gaps['bin-east_wall'] = round(layout['walls'][east][0][0] - (layout['bins']['can']['centre'][0] + bx / 2), 4)
    return dict(per_case=out, summary=list(summary.values()), spacing_m=gaps,
                bin_observed=False, registration_source='nominal_layout_only',
                lip_below_lidar_plane=layout['bin_size']['lip_below_lidar_plane'], lip_note=layout['bin_size']['lip_note'],
                size_rule=layout['bin_size']['rule'], used_xy=layout['bin_size']['used_xy'],
                note='Real registration needs AprilTag observation (IDs 30/31/32); no bin is present in the p3_A/B/C rasters.')


# ---------------------------------------------------------------- carry replay (verified_carry, virtual clock)
def floor_polygon():
    fv = json.loads((LESSON.parents[1] / 'artifacts/drive_pose_v1/floor_view.json').read_text())
    poly = np.array(fv['centre']['border_floor_polygon_xy'], float)
    # dedupe consecutive duplicates; keep order (convex in practice)
    keep = [poly[0]]
    for p in poly[1:]:
        if np.linalg.norm(p - keep[-1]) > 1e-9:
            keep.append(p)
    sys.path.insert(0, str(HERE))
    from se2_envelope import convex_hull
    return np.array(convex_hull(keep)), fv['contract_sha256']


def timed_poses(world, states):
    """Virtual times along the state trace (forward/back at V_LIN, rotations at V_ANG), sub-sampled <= .04 m / 5 deg."""
    out = []; t = 0.
    poses = [world.pose(s) for s in states]
    out.append((t, poses[0]))
    for p, q in zip(poses, poses[1:]):
        d = math.hypot(q[0] - p[0], q[1] - p[1]); da = wrap(q[2] - p[2])
        dt = d / V_LIN + abs(da) / V_ANG
        n = max(1, math.ceil(d / .04), math.ceil(abs(da) / math.radians(5)))
        for i in range(1, n + 1):
            out.append((t + dt * i / n, (p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n, p[2] + da * i / n)))
        t += dt
    return out


def vc_cells_in_poly(poly, s=.05):
    lo = np.floor(poly.min(0) / s).astype(int); hi = np.floor(poly.max(0) / s).astype(int)
    cells = []
    for ix in range(lo[0], hi[0] + 1):
        for iy in range(lo[1], hi[1] + 1):
            corners = np.array([[ix, iy], [ix + 1, iy], [ix, iy + 1], [ix + 1, iy + 1]], float) * s
            if point_in_convex(poly, corners).all():
                cells.append((ix, iy))
    return cells


def vc_cells_hit_by_poly(poly, s=.05):
    lo = np.floor(poly.min(0) / s).astype(int); hi = np.floor(poly.max(0) / s).astype(int)
    cand = [(ix, iy) for ix in range(lo[0], hi[0] + 1) for iy in range(lo[1], hi[1] + 1)]
    centres = (np.array(cand, float) + .5) * s
    return {c for c, ctr in zip(cand, centres) if poly_hits_squares(poly, ctr[None], s / 2, 0.)}


def carry_replay(maps_dir, layout, envs, letter, margin, scenario='S1c_observed_centre', pairs=None):
    """Outbound: start -> bin(type of zone item) -> zone stance (pick) in S1c (zones observed at centre, standing).
    Return: VerifiedCarry.lock_return with the E2 disk radius along the reversed history back to the bin stance;
    plus the oriented-polygon comparison over the same poses. Camera flags are passed as ASSUMED True."""
    sys.path.insert(0, str(LESSON))
    from verified_carry import VerifiedCarry
    meta, blocked, _ = _map(maps_dir, letter); fit = layout['fits'][letter]
    floor, floor_sha = floor_polygon()
    results = []
    pairs = pairs or [(z, it, layout['items'][it]['bin']) for z, it in layout['centre_assignment'].items()]
    for zone, item, binname in pairs:
        st0 = scenario_defs(layout)[scenario]
        objs = layout_to_map_objects(scenario_objects(layout, st0, margin), fit)
        w1 = World(meta, blocked, envs['E1']['poly'], objs)
        sx, sy, syaw = layout['start']
        start = w1.start_state(to_map([sx, sy], fit), syaw - math.radians(fit['deg']))
        cost, parent, _ = w1.dijkstra(start)
        ev = evaluate(w1, layout, fit, cost, st0) if cost else {}
        if not ev or not ev[binname]['path_found']:
            results.append(dict(zone=zone, item=item, bin=binname, scenario=scenario, outbound='no_path_start_to_bin')); continue
        leg1 = trace(parent, tuple(ev[binname]['state']))
        cost2, parent2, _ = w1.dijkstra(leg1[-1])
        ev2 = evaluate(w1, layout, fit, cost2, st0)
        if ev2.get(zone + '_grasp', {}).get('path_found'):
            pick_state = tuple(ev2[zone + '_grasp']['state']); pick_kind = 'nominal_reach_stance'
        else:
            # fallback: reached stance facing the item (bearing <= BEARING_TOL) with the item centre nearest the base
            c_map = to_map(np.asarray(st0[zone][3:5] if st0[zone][0] == 'observed' else layout['zones'][zone]['centre'], float), fit); cand = []
            for s_, _c in cost2.items():
                ps = w1.pose(s_); bearing = math.atan2(c_map[1] - ps[1], c_map[0] - ps[0])
                if abs(wrap(bearing - ps[2])) <= BEARING_TOL:
                    cand.append((math.hypot(c_map[0] - ps[0], c_map[1] - ps[1]), _c, s_))
            if not cand:
                results.append(dict(zone=zone, item=item, bin=binname, scenario=scenario, outbound='no_stance_facing_item_after_bin')); continue
            dist, _, pick_state = min(cand); pick_kind = f'nearest_pregrasp_NOT_reachable(item_centre_from_base_origin={dist:.3f} m, nominal reach x<=.22)'
        leg2 = trace(parent2, pick_state)
        states = leg1 + leg2[1:]; bin_index_state = len(leg1) - 1
        tp = timed_poses(w1, states)
        # index of the bin stance pose in the timed list
        t_bin = sum(1 for _ in timed_poses(w1, leg1)) - 1
        now = [0.]
        vc = VerifiedCarry(f'p3_{letter}_fixture', resolution=.05, clock=lambda: now[0])
        # obstacle cells for camera clearing: raster + scenario objects in the VC grid
        obst = set()
        for n, op in objs:
            obst |= vc_cells_hit_by_poly(op)
        cleared_log = {}
        for t, (x, y, yaw) in tp:
            now[0] = t
            vc.record_traversed_pose([x, y], vc.revision, observed_position=True, stamp=t)
            cells = [c for c in vc_cells_in_poly(place(floor, x, y, yaw)) if c not in obst
                     and not w1.raster_hit(rect_poly((c[0] + .5) * .05, (c[1] + .5) * .05, .025, .025), 0.)]
            vc.camera_clear(cells, t, vc.revision, calibration_verified=True, full_ground_visibility=True)
            for c in cells:
                cleared_log[c] = t
        t_pick = tp[-1][0]; t_bin_time = tp[t_bin][0]
        # history index of bin stance: history has one entry per timed pose
        r_disk = float(envs['E2']['disk_radius_m'])
        lock = vc.lock_return(tp[-1][1][:2], r_disk, vc.revision, envelope_verified=True, target_index=t_bin)
        # carry duration back along the same poses
        t_ret = t_pick - t_bin_time
        # polygon comparison: E2 swept over the reversed poses (same headings, reverse driving)
        swept = set()
        for _, (x, y, yaw) in tp[t_bin:]:
            swept |= vc_cells_hit_by_poly(place(np.asarray(envs['E2']['poly']), x, y, yaw))
        fresh_at_pick = {c for c, t in cleared_log.items() if 0 <= t_pick - t <= TTL_S}
        missing_poly = swept - fresh_at_pick
        oldest_needed = min((cleared_log[c] for c in swept if c in cleared_log), default=None)
        disk_cells = set()
        path = [np.array(tp[-1][1][:2])] + [np.array(p[1][:2]) for p in reversed(tp[t_bin:-1])]
        for a, b in zip(path, path[1:]):
            disk_cells |= vc.capsule_cells(a, b, r_disk)
        never_seen_disk = len(disk_cells - set(cleared_log)); never_seen_poly = len(swept - set(cleared_log))
        results.append(dict(
            zone=zone, item=item, bin=binname, scenario=scenario, outbound='ok', pick_stance=pick_kind, outbound_s=round(t_pick, 2), bin_to_pick_s=round(t_ret, 2),
            carry_return_s_estimate=round(t_ret, 2),
            disk=dict(radius_m=round(r_disk, 4), lock_return=lock if not lock.get('allowed') else dict(allowed=True),
                      cells=len(disk_cells), never_camera_seen=never_seen_disk),
            polygon=dict(cells=len(swept), never_camera_seen=never_seen_poly, not_fresh_at_pick=len(missing_poly),
                         ok_at_pick=not missing_poly,
                         oldest_evidence_age_at_pick_s=None if oldest_needed is None else round(t_pick - oldest_needed, 2),
                         ttl_ok_through_return_with_zero_pick_time=None if oldest_needed is None else (t_pick + t_ret - oldest_needed) <= TTL_S),
            camera_flags_assumed_true=True, floor_view_contract_sha256=floor_sha))
    return results


# ---------------------------------------------------------------- driver
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main(maps_dir, env_json, out, workers=22):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    layout = json.loads(LAYOUT_PATH.read_text()); envs = json.loads(Path(env_json).read_text())
    maps_dir = str(Path(maps_dir).resolve())
    t0 = time.monotonic()
    reach_table()
    scen = scenario_defs(layout)
    base_jobs = []
    for letter in 'ABC':
        base_jobs.append(dict(letter=letter, env_name='E0', scenario='S0_all_keepout', states=scen['S0_all_keepout'], margin=None, headings=8))
        for env in ('E0', 'E1'):
            base_jobs.append(dict(letter=letter, env_name=env, scenario='S0_all_keepout', states=scen['S0_all_keepout'], margin=None))
        for m in OBS_MARGINS:
            base_jobs.append(dict(letter=letter, env_name='E1', scenario='S1c_observed_centre', states=scen['S1c_observed_centre'], margin=m))
            for z in layout['zones']:
                for env in ('E1', 'E2'):
                    base_jobs.append(dict(letter=letter, env_name=env, scenario=f'S2_{z}_cleared', states=scen[f'S2_{z}_cleared'], margin=m))
    jobs = []
    for j in base_jobs:
        for level in ('nominal', 'robust_03', 'robust_05'):
            perts = perturbations(None if level == 'nominal' else layout['fit_perturbations'][level])
            for p in perts:
                if level != 'nominal' and p == (0., 0., 0.):
                    continue                                     # nominal shared
                if j.get('headings') == 8 and level != 'nominal':
                    continue
                jobs.append(dict(j, maps_dir=maps_dir, envelope=envs[j['env_name']]['poly'], pert=p, level=level,
                                 margin=j['margin'] if j['margin'] is not None else .05, margin_label=j['margin']))
    rng = np.random.default_rng(RANDOM_SEED); rounds = [random_round(layout, rng) for _ in range(RANDOM_ROUNDS)]
    for letter in 'ABC':
        for m in OBS_MARGINS:
            for k, st in enumerate(rounds):
                jobs.append(dict(letter=letter, env_name='E1', scenario=f'S1r_{k:02d}', states=st, margin=m, margin_label=m, maps_dir=maps_dir,
                                 envelope=envs['E1']['poly'], pert=(0., 0., 0.), level='nominal'))
    print('jobs', len(jobs), flush=True)
    # group by map so per-process map cache is reused
    jobs.sort(key=lambda j: (j['letter'], j['env_name']))
    with ProcessPoolExecutor(workers) as ex:
        rows = []
        for i, r in enumerate(ex.map(run_job, jobs, chunksize=4)):
            r['level'] = jobs[i]['level']; r['margin_label'] = jobs[i]['margin_label']; rows.append(r)
            if i % 200 == 0:
                print(i, round(time.monotonic() - t0, 1), flush=True)
    # summarise
    table = {}
    for r in rows:
        if r['scenario'].startswith('S1r_'):
            continue
        key = (r['letter'], r['env'], r['scenario'], r['margin_label'], r['headings'])
        e = table.setdefault(key, dict(map=r['letter'], env=r['env'], scenario=r['scenario'], observed_margin_m=r['margin_label'], headings=r['headings'],
                                       goals={g: dict(nominal=None, robust_03=None, robust_05=None, n_03=0, n_05=0) for g in GOALS}))
        for g in GOALS:
            f = r['goals'][g]['path_found']; ge = e['goals'][g]
            if r['level'] == 'nominal':
                ge['nominal'] = f; ge['nominal_detail'] = r['goals'][g]
                if ge['robust_03'] is None:
                    ge['robust_03'] = f
                else:
                    ge['robust_03'] &= f
                if ge['robust_05'] is None:
                    ge['robust_05'] = f
                else:
                    ge['robust_05'] &= f
            elif r['level'] == 'robust_03':
                ge['n_03'] += 1; ge['robust_03'] = f if ge['robust_03'] is None else ge['robust_03'] and f
                ge['robust_05'] = ge['robust_05']                      # 03 combos are not part of 05
            else:
                ge['n_05'] += 1; ge['robust_05'] = f if ge['robust_05'] is None else ge['robust_05'] and f
    for e in table.values():
        for ge in e['goals'].values():
            if e['headings'] == 8:
                ge['robust_03'] = ge['robust_05'] = None             # not evaluated (v1 reproduction only)
    rand = {}
    for r in rows:
        if not r['scenario'].startswith('S1r_'):
            continue
        k = (r['letter'], r['margin_label'])
        d = rand.setdefault(k, dict(map=r['letter'], observed_margin_m=r['margin_label'], rounds=0, found={g: 0 for g in GOALS}))
        d['rounds'] += 1
        for g in GOALS:
            d['found'][g] += bool(r['goals'][g]['path_found'])
    carry = {f'{letter}_{m}': carry_replay(maps_dir, layout, envs, letter, m) for letter in 'ABC' for m in OBS_MARGINS}
    common = dict(operational=False, ros_started=False, real_envelope_verified=False, live_localization_verified=False,
                  object_footprint_source=layout['object_footprint_source'], ttl_s=TTL_S, pad_m=PAD,
                  layout_sha256=sha(LAYOUT_PATH), envelope_sha256=sha(env_json), script_sha256=sha(__file__),
                  maps_dir=maps_dir, map_sha256={l: sha(Path(maps_dir) / f'p3_{l}.pgm') for l in 'ABC'})
    (out / 'results.json').write_text(json.dumps(dict(common, schema='p3_se2_fixture_v2_results', table=list(table.values()),
                                                      random_rounds=dict(seed=RANDOM_SEED, n=RANDOM_ROUNDS, rounds=[{z: list(v) for z, v in st.items()} for st in rounds], summary=list(rand.values())),
                                                      limitations=['Nominal layout, approximate fit, 5 cm SLAM raster, nominal Nav2/URDF envelopes; not measured',
                                                                   'Lattice SE2 search (16 headings, sampled edges + displacement bound); no controller, no dynamics',
                                                                   'Zone observed/cleared states are ASSUMED scenarios (object_footprint_source=nominal_dims); not operational',
                                                                   'Reach = approach_r6.reachable_nominal (R6 nominal IK) only; no grasp/drop certification',
                                                                   'p3_A/B/C may be practice maps; competition layout is drawn from 7 drawings']), indent=1, default=float))
    (out / 'gaps.json').write_text(json.dumps(dict(common, schema='p3_se2_fixture_v2_gaps', nominal_layout=nominal_gap_table(layout),
                                                   envelope_widths={k: dict(width_y_m=round(2 * max(abs(p[1]) for p in envs[k]['poly']), 4),
                                                                            disk_radius_m=round(envs[k]['disk_radius_m'], 4)) for k in ('E0', 'E1', 'E2')},
                                                   raster_zone_gaps=map_gap_table(maps_dir, layout)), indent=1, default=float))
    (out / 'bins.json').write_text(json.dumps(dict(common, schema='p3_se2_fixture_v2_bins', **bin_registration(maps_dir, layout)), indent=1, default=float))
    (out / 'carry_replay.json').write_text(json.dumps(dict(common, schema='p3_se2_fixture_v2_carry', speeds=dict(v_lin=V_LIN, v_ang=V_ANG),
                                                           assumption='Outbound start->bin->zone in S1c (zones observed at centre). Zone-observation TTL is not re-applied along the route here; see results S0 vs S1c for which goals depend on observed zones.',
                                                           replay=carry), indent=1, default=float))
    print('done', round(time.monotonic() - t0, 1))


SUPPLEMENT_PAIRS = {'S2_T1_cleared': [('T1', 'zone_empty', 'pet'), ('T1', 'zone_empty', 'pack')],
                    'S2_T3_cleared': [('T3', 'zone_empty', 'pet'), ('T3', 'zone_empty', 'pack')]}


def supplement(maps_dir, env_json, out_file):
    """Geometric carry-rule comparison where a bin is reachable (S2: one zone cleared, item placement ignored)."""
    out_file = Path(out_file)
    if out_file.exists():
        raise SystemExit('refusing to overwrite')
    layout = json.loads(LAYOUT_PATH.read_text()); envs = json.loads(Path(env_json).read_text()); maps_dir = str(Path(maps_dir).resolve())
    rep = {f'{l}_{m}_{sc}': carry_replay(maps_dir, layout, envs, l, m, sc, pr) for l in 'ABC' for m in OBS_MARGINS for sc, pr in SUPPLEMENT_PAIRS.items()}
    out_file.write_text(json.dumps(dict(schema='p3_se2_fixture_v2_carry_supplement', operational=False, ros_started=False, real_envelope_verified=False,
        object_footprint_source=layout['object_footprint_source'], ttl_s=TTL_S, speeds=dict(v_lin=V_LIN, v_ang=V_ANG),
        assumption='SUPPLEMENTARY: S1c (zones observed) reaches no bin in any map, so the main replay has no outbound route. Here one zone is cleared (S2) and the carry start is the stance facing the empty zone centre; it compares the verified_carry disk with the oriented E2 polygon and evidence age only. Not a mission sequence.',
        layout_sha256=sha(LAYOUT_PATH), envelope_sha256=sha(env_json), script_sha256=sha(__file__), replay=rep), indent=1, default=float))
    return rep


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == '--carry-supplement':
    supplement(sys.argv[2], sys.argv[3], sys.argv[4]); sys.exit(0)

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('maps_dir'); ap.add_argument('envelope_json'); ap.add_argument('out')
    ap.add_argument('--workers', type=int, default=22)
    a = ap.parse_args()
    main(a.maps_dir, a.envelope_json, a.out, a.workers)
