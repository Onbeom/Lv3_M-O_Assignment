#!/usr/bin/env python3
"""D1 (a)/(b) replay of the D set-aside policy on a 2.5 cm robot-position grid (L3-28 C2, L3-29 0-CZ step 3).

Pure calculation: no ROS, no device, operational=False. se2_fixture_v2.py (446b66af) is imported, never modified.
Map rasters stay native 5 cm (unknown = blocked) with the same PAD and sample-displacement margin; only the robot
state grid is 2.5 cm (user decision 7, adopted D1). No tape-zone keepout (user decision 4): objects are the observed
item outlines + OBJECT_MARGIN (.08, L3-27 D2 default); the item being approached uses outline + TARGET_MARGIN
(.02, approach_r6 D2 rule).

Placement modes (pre-registered, same seed family as the fixture):
  (a) 'anywhere': each of the 3 items uniformly inside the arena layout box, rejected while its outline + .08 hits the
      map raster (walls, unknown), a bin, or the start footprint (E1 at start + .10).
  (b) 'zones': se2_fixture_v2.random_round (inside the 205 mm tape zones, one item per zone).
Mission (user decision 5, D policy): items in order of current path cost; leg 1 = current pose -> grasp pose of the
item (E1); leg 2 = grasp pose -> its bin drop pose (carry envelope). If a leg has no path: small A at that decision
point = try setting aside 1, then 2 of the other remaining items (each must itself be graspable from the current pose
with the obstacles of that moment); pick the subset with the fewest items, then the lowest leg cost. Caps: one
set-aside per object, three in total. Set-aside location is NOT modelled (assumed off-route, seen_clear; recorded).
Carry envelopes: 'E1' (payload inside the E1 outline) and 'E2' (hypothetical payload disk r .19, L3-27).
Bin observation-first (decision 5) is reported as: bin drop pose reachable from the start with all items present.
Run: python3 se2_dpolicy_v1.py MAPS_DIR ENVELOPE_JSON OUT_DIR
"""
import hashlib, itertools, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import se2_fixture_v2 as F

STATE_RES = .025
OBJECT_MARGIN, TARGET_MARGIN = .08, .02
START_CLEAR = .10
ROUNDS = 30
SEED_A, SEED_B = 20261205, F.RANDOM_SEED          # (b) reuses the fixture seed -> same zone placements as L3-27
MAX_PER_OBJECT, MAX_TOTAL = 1, 3
MAX_STATES = 900000
PREREG = dict(schema='se2_dpolicy_prereg_v1', state_res_m=STATE_RES, raster='native 5 cm, unknown blocked', pad_m=F.PAD,
              object_margin_m=OBJECT_MARGIN, target_margin_m=TARGET_MARGIN, start_clear_m=START_CLEAR, rounds=ROUNDS,
              seeds=dict(a=SEED_A, b=SEED_B), caps=dict(per_object=MAX_PER_OBJECT, total=MAX_TOTAL), headings=16,
              carry_envelopes=['E1', 'E2'], maps=['A', 'B', 'C'], fit='nominal only', set_aside_location='not modelled')


class World25(F.World):
    """Robot state grid STATE_RES on top of the native raster (self.res stays the raster resolution)."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.sres = STATE_RES; self.sw = int(math.ceil(self.w * self.res / self.sres)); self.sh = int(math.ceil(self.h * self.res / self.sres))

    def cell_xy(self, ix, iy):
        return self.origin + (np.array([ix, iy]) + .5) * self.sres

    def neighbours(self, s):
        x, y, h = s; dx, dy = self.dirs[h]; n = self.n_h
        out = [((x, y, (h + 1) % n), .08 * abs(F.wrap(self.angles[(h + 1) % n] - self.angles[h])) / (math.pi / 4)),
               ((x, y, (h - 1) % n), .08 * abs(F.wrap(self.angles[(h - 1) % n] - self.angles[h])) / (math.pi / 4)),
               ((x + dx, y + dy, h), math.hypot(dx, dy) * self.sres),
               ((x - dx, y - dy, h), 1.4 * math.hypot(dx, dy) * self.sres)]
        return [(t, c) for t, c in out if 0 <= t[0] < self.sw and 0 <= t[1] < self.sh]

    def start_state(self, xy, yaw):
        ix, iy = np.floor((np.asarray(xy) - self.origin) / self.sres).astype(int)
        h = min(range(self.n_h), key=lambda k: abs(F.wrap(self.angles[k] - yaw)))
        return (int(ix), int(iy), h)


def arena_box(layout):
    pts = np.array([p for a, b in layout['walls'].values() for p in (a, b)], float)
    return pts.min(0), pts.max(0)


def random_anywhere(layout, rng, blocked_fn, start_poly):
    lo, hi = arena_box(layout); items = sorted(layout['items']); st = {}
    placed = []
    for k, it in enumerate(items):
        for _ in range(5000):
            posture = 'standing' if rng.random() < .5 else 'lying'
            yaw = float(rng.uniform(0, math.pi)); cx, cy = (float(rng.uniform(lo[i], hi[i])) for i in (0, 1))
            p = F.item_poly(layout, it, posture, cx, cy, yaw, OBJECT_MARGIN)
            if blocked_fn(p) or F.poly_hits_poly(p, start_poly, START_CLEAR) or any(F.poly_hits_poly(p, q, 0.) for q in placed):
                continue
            placed.append(p); st[f'R{k}'] = ('observed', it, posture, cx, cy, yaw); break
        else:
            raise RuntimeError('could not place item')
    return st


def objects(layout, items, fit, target=None):
    """Map-frame obstacle polygons: bins + remaining items (target with TARGET_MARGIN, others OBJECT_MARGIN)."""
    out = []
    bx, by = layout['bin_size']['used_xy']
    for b, spec in layout['bins'].items():
        out.append(('bin:' + b, F.to_map(F.rect_poly(*spec['centre'], bx / 2, by / 2), fit)))
    for k, st in items.items():
        m = TARGET_MARGIN if k == target else OBJECT_MARGIN
        out.append(('item:' + k, F.to_map(F.item_poly(layout, st[1], st[2], st[3], st[4], st[5], m), fit)))
    return out


def grasp_eval(pose, item_map_xy):
    grasp, _, _ = F.reach_table()
    bearing = math.atan2(item_map_xy[1] - pose[1], item_map_xy[0] - pose[0])
    if abs(F.wrap(bearing - pose[2])) > F.BEARING_TOL: return False
    return F.reachable(grasp, *F.base_frame(item_map_xy, pose))


class Sim:
    def __init__(self, maps_dir, letter, envs, carry):
        self.layout = json.loads(F.LAYOUT_PATH.read_text()); self.fit = self.layout['fits'][letter]
        self.meta, self.blocked, _ = F._map(maps_dir, letter); self.envs = envs; self.carry = carry; self.n_dij = 0; self.memo = {}

    def world(self, env, objs):
        return World25(self.meta, self.blocked, self.envs[env]['poly'], objs, 16)

    def search(self, env, items, start, target=None):
        w = self.world(env, objects(self.layout, items, self.fit, target)); self.n_dij += 1
        cost, parent, status = w.dijkstra(start, max_states=MAX_STATES)
        return w, cost, status

    def best(self, w, cost, test):
        b = None
        for s, c in cost.items():
            if (b is None or c < b[1]) and test(w.pose(s)): b = (s, c)
        return b

    def item_xy(self, st):
        return F.to_map(np.array(st[3:5], float), self.fit)

    def leg(self, env, items, start, goal_fn, target=None, goal_key=None):
        key = (env, tuple(sorted(items)), target, start, goal_key)
        if goal_key is not None and key in self.memo: return self.memo[key]
        w, cost, status = self.search(env, items, start, target)
        r = (self.best(w, cost, goal_fn), status)
        if goal_key is not None: self.memo[key] = r
        return r

    def bin_fn(self, binname):
        return lambda p: F.bin_goal_eval(None, self.layout, self.fit, binname, p) is not None

    def try_leg(self, env, items, start, goal_fn, target, caps, goal_key=None):
        """Leg with small A on failure. Returns (state, cost, removed_ids, status) or None."""
        b, status = self.leg(env, items, start, goal_fn, target, goal_key)
        if b: return b[0], b[1], [], status
        others = [k for k in items if k != target and caps['per'].get(k, 0) < MAX_PER_OBJECT]
        for n in (1, 2):
            if caps['total'] + n > MAX_TOTAL: break
            opts = []
            for sub in itertools.combinations(others, n):
                rest = {k: v for k, v in items.items() if k not in sub}
                b, _ = self.leg(env, rest, start, goal_fn, target, goal_key)
                if not b: continue
                ok = True                                          # each blocker graspable now (others still present)
                for k in sub:
                    g, _ = self.leg('E1', items, start, lambda p, xy=self.item_xy(items[k]): grasp_eval(p, xy), k, ('grasp', k))
                    if not g: ok = False; break
                if ok: opts.append((b[1], sub, b[0]))
            if opts:
                c, sub, s = min(opts)
                return s, c, list(sub), 'set_aside'
        return None

    def run(self, items):
        start_xy = self.layout['start']
        w0 = self.world('E1', objects(self.layout, items, self.fit))
        cur = w0.start_state(F.to_map(start_xy[:2], self.fit), start_xy[2] - math.radians(self.fit['deg']))
        rep = dict(set_aside=[], delivered=[], bins_seen_first={}, fail=None)
        w, cost, status = self.search('E1', items, cur)
        rep['start_search'] = status
        for b in self.layout['bins']:
            rep['bins_seen_first'][b] = self.best(w, cost, self.bin_fn(b)) is not None
        caps = dict(per={}, total=0); items = dict(items)
        while items:
            # choose the next item by leg-1 cost (direct), then fall back to any item with small A
            order = []
            for k, st in items.items():
                b, _ = self.leg('E1', items, cur, lambda p, xy=self.item_xy(st): grasp_eval(p, xy), k, ('grasp', k))
                order.append((b[1] if b else math.inf, k))
            order.sort()
            progressed = False
            for _, k in order:
                st = items[k]
                r1 = self.try_leg('E1', items, cur, lambda p, xy=self.item_xy(st): grasp_eval(p, xy), k, caps, ('grasp', k))
                if r1 is None: continue
                s1, c1, rm1, _ = r1
                rest = {kk: v for kk, v in items.items() if kk not in rm1 and kk != k}
                binname = self.layout['items'][st[1]]['bin']
                r2 = self.try_leg(self.carry, rest, s1, self.bin_fn(binname), None, dict(per=caps['per'], total=caps['total'] + len(rm1)),
                                  ('bin', binname))
                if r2 is None: continue
                s2, c2, rm2, _ = r2
                for x in rm1 + rm2:
                    caps['per'][x] = caps['per'].get(x, 0) + 1; caps['total'] += 1
                    rep['set_aside'].append(dict(item=items[x][1], for_item=st[1], leg=1 if x in rm1 else 2))
                # set-aside items are assumed placed off-route and stay obstacles? (not modelled: removed from the scene)
                for x in rm1 + rm2: items.pop(x)
                items.pop(k); rep['delivered'].append(dict(item=st[1], leg1_cost=round(c1, 3), leg2_cost=round(c2, 3)))
                cur = s2; progressed = True; break
            if not progressed:
                rep['fail'] = dict(remaining=[items[k][1] for k in items]); break
        # set-aside items still need delivery: count them as not delivered unless picked later (not modelled)
        rep['n_set_aside'] = len(rep['set_aside']); rep['complete'] = rep['fail'] is None and not rep['set_aside']
        rep['complete_with_set_aside'] = rep['fail'] is None
        rep['dijkstras'] = self.n_dij
        return rep


def empty_bin_check(job):
    """Carry envelope on an empty scene (bins only): which bin drop poses are reachable from the start at all."""
    sim = Sim(job['maps_dir'], job['letter'], job['envs'], job['carry']); L = sim.layout
    w0 = sim.world(job['carry'], objects(L, {}, sim.fit))
    cur = w0.start_state(F.to_map(L['start'][:2], sim.fit), L['start'][2] - math.radians(sim.fit['deg']))
    w, cost, status = sim.search(job['carry'], {}, cur)
    return dict(letter=job['letter'], carry=job['carry'], status=status, bins={b: sim.best(w, cost, sim.bin_fn(b)) is not None for b in L['bins']})


def run_job(job):
    t0 = time.monotonic()
    sim = Sim(job['maps_dir'], job['letter'], job['envs'], job['carry'])
    items = {k: tuple(v) for k, v in job['items'].items()}
    r = sim.run(items)
    return dict(letter=job['letter'], mode=job['mode'], round=job['round'], carry=job['carry'], items=job['items'], operational=False,
                elapsed_s=round(time.monotonic() - t0, 1), **r)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def make_rounds(maps_dir, envs):
    layout = json.loads(F.LAYOUT_PATH.read_text()); out = {}
    rb = np.random.default_rng(SEED_B); zb = [F.random_round(layout, rb) for _ in range(ROUNDS)]
    for letter in 'ABC':
        fit = layout['fits'][letter]; meta, blocked, _ = F._map(maps_dir, letter)
        w = World25(meta, blocked, envs['E1']['poly'], [], 16)
        bins = [F.rect_poly(*s['centre'], *(np.array(layout['bin_size']['used_xy']) / 2)) for s in layout['bins'].values()]
        def hit(p_layout):
            if any(F.poly_hits_poly(p_layout, b, 0.) for b in bins): return True
            return bool(w.raster_hit(F.to_map(p_layout, fit), 0.))
        sx, sy, syaw = layout['start']
        start_poly = F.place(np.asarray(envs['E1']['poly']), sx, sy, syaw)
        ra = np.random.default_rng(SEED_A + ord(letter))
        out[letter] = dict(a=[random_anywhere(layout, ra, hit, start_poly) for _ in range(ROUNDS)], b=zb)
    return out


def main(maps_dir, env_json, out, workers=22):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    maps_dir = str(Path(maps_dir).resolve()); envs = json.loads(Path(env_json).read_text())
    (out / 'prereg.json').write_text(json.dumps(dict(PREREG, script_sha256=sha(__file__), fixture_sha256=sha(F.__file__),
                                                     layout_sha256=sha(F.LAYOUT_PATH), envelopes_sha256=sha(env_json)), indent=1))
    t0 = time.monotonic(); F.reach_table()
    rounds = make_rounds(maps_dir, envs)
    (out / 'rounds.json').write_text(json.dumps(rounds, indent=1))
    with ProcessPoolExecutor(6) as ex:
        empty = list(ex.map(empty_bin_check, [dict(maps_dir=maps_dir, envs=envs, letter=L, carry=c) for L in 'ABC' for c in ('E1', 'E2')]))
    (out / 'empty_scene_bins.json').write_text(json.dumps(empty, indent=1))
    ok = {(e['letter'], e['carry']) for e in empty if any(e['bins'].values())}
    jobs = [dict(maps_dir=maps_dir, envs=envs, letter=L, mode=m, round=i, carry=c, items=st)
            for L in 'ABC' for m in 'ab' for i, st in enumerate(rounds[L][m]) for c in ('E1', 'E2') if (L, c) in ok]
    print('empty-scene bins', json.dumps(empty), 'jobs', len(jobs), flush=True)
    rows = []
    with ProcessPoolExecutor(workers) as ex:
        for i, r in enumerate(ex.map(run_job, jobs, chunksize=1)):
            rows.append(r)
            if i % 20 == 0: print(i, round(time.monotonic() - t0, 1), flush=True)
    summ = {}
    for r in rows:
        e = summ.setdefault(f"{r['letter']}_{r['mode']}_{r['carry']}", dict(n=0, complete=0, complete_with_set_aside=0, set_aside_total=0,
                                                                          delivered_hist=[0, 0, 0, 0], bins_seen_first={}))
        e['n'] += 1; e['complete'] += r['complete']; e['complete_with_set_aside'] += r['complete_with_set_aside']
        e['set_aside_total'] += r['n_set_aside']; e['delivered_hist'][len(r['delivered'])] += 1
        for b, v in r['bins_seen_first'].items(): e['bins_seen_first'][b] = e['bins_seen_first'].get(b, 0) + bool(v)
    rep = dict(schema='se2_dpolicy_v1', operational=False, summary=summ, empty_scene_bins=empty, rows=rows, elapsed_s=round(time.monotonic() - t0, 1),
               limitations=['nominal layout fit only (no +/-.03 perturbation)', 'set-aside location not modelled (assumed off-route, seen_clear)',
                            'set-aside items are removed from the scene and not delivered afterwards (complete counts only rounds with no set-aside)',
                            'grasp reach = approach_r6.reachable_nominal (nominal URDF), bearing tol .20',
                            'E2 carry is hypothetical (carry pose undefined)', 'camera observation / seen_clear history not simulated here'])
    (out / 'results.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:4])
