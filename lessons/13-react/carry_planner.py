"""SE2 lattice planner inside seen cells, for the carry gate (plan 14-C). Pure, simulation/design use, operational=False.

It only proposes a path; carry_route_gate.CarryGate.authorize decides. Forward motion and in-place rotation only (no reverse
while holding). State lattice: 2.5 cm steps anchored at the current pose, 16 headings. Because the steps are multiples of
the evidence grid, the swept cells of one edge are a fixed offset set per heading, computed with the gate's own function."""
import heapq
import math

import numpy as np

import carry_route_gate as G

STEPS = [(1, 0), (2, 1), (1, 1), (1, 2)]
DIRS = []
for _k in range(4):
    for _v in STEPS:
        for _ in range(_k): _v = (-_v[1], _v[0])
        DIRS.append(_v)
ANG = [math.atan2(d[1], d[0]) for d in DIRS]
N = len(DIRS)


def rotation(p, yaw1, step=math.radians(15.)):
    da = G.wrap(yaw1 - p[2]); n = max(1, math.ceil(abs(da) / step))
    return [(p[0], p[1], G.wrap(p[2] + da * i / n)) for i in range(1, n + 1)]


def plan(cells, current, goal, inflation, poly, goal_yaw_tol=math.pi, max_states=400000):
    """cells: usable cells. goal (x, y, yaw): reached within half a lattice diagonal (<= gate START_TOL_M) and
    goal_yaw_tol. Returns [(x, y, yaw)] from `current`, or None."""
    if not cells: return None
    x0, y0, yaw0 = current; o = np.array(G.cell_of(x0, y0)); grow = inflation + 1e-6
    A = np.array(list(cells)); lo = A.min(0) - 1; hi = A.max(0) + 2; ok = np.zeros(hi - lo, bool); ok[tuple((A - lo).T)] = True
    def offs(P): return np.array(sorted(G.swept_cells(poly, P, grow))) - o
    cache = {}
    def edge(kind, h):
        if (kind, h) not in cache:
            p = (x0, y0, ANG[h])
            cache[kind, h] = offs([p, (x0 + DIRS[h][0] * G.RES, y0 + DIRS[h][1] * G.RES, ANG[h])] if kind == 'f'
                                  else [p, *rotation(p, ANG[(h + 1) % N])])
        return cache[kind, h]
    def free(off, i, j):
        idx = off + o + [i, j] - lo
        if (idx < 0).any() or (idx >= ok.shape).any(): return False
        return bool(ok[idx[:, 0], idx[:, 1]].all())
    h0 = min(range(N), key=lambda k: abs(G.wrap(ANG[k] - yaw0)))
    if not free(offs([current, (x0, y0, ANG[h0])]), 0, 0): return None
    gi, gj = round((goal[0] - x0) / G.RES), round((goal[1] - y0) / G.RES)
    hc = lambda s: math.hypot(s[0] - gi, s[1] - gj) * G.RES
    start = (0, 0, h0); cost = {start: 0.}; par = {}; heap = [(hc(start), start)]; done = set()
    while heap and len(done) < max_states:
        _, s = heapq.heappop(heap)
        if s in done: continue
        done.add(s); i, j, h = s
        if (i, j) == (gi, gj) and abs(G.wrap(ANG[h] - goal[2])) <= goal_yaw_tol:
            st = [s]
            while st[-1] in par: st.append(par[st[-1]])
            path = [tuple(current)]
            if abs(G.wrap(ANG[h0] - yaw0)) > 1e-9: path.append((x0, y0, ANG[h0]))
            for a, b in zip(st[::-1], st[::-1][1:]):
                if a[2] != b[2]: path += rotation(path[-1], ANG[b[2]])
                else: path.append((x0 + b[0] * G.RES, y0 + b[1] * G.RES, ANG[b[2]]))
            return path if len(path) > 1 else None
        nb = [((i + DIRS[h][0], j + DIRS[h][1], h), math.hypot(*DIRS[h]) * G.RES, 'f', h, i, j),
              ((i, j, (h + 1) % N), .04, 'r', h, i, j), ((i, j, (h - 1) % N), .04, 'r', (h - 1) % N, i, j)]
        for t, c, kind, hh, a, b in nb:
            g = cost[s] + c
            if g < cost.get(t, math.inf) and free(edge(kind, hh), a, b): cost[t] = g; par[t] = s; heapq.heappush(heap, (g + hc(t), t))
    return None


def plan_exact(cells, current, goal, inflation, poly, goal_yaw_tol=math.pi, max_states=400000):
    """plan(), then an in-place rotation to the exact goal heading when the lattice heading differs. The gate re-routes only
    to the authorised goal heading (Codex MISSION-SIM R3); the rotation sweep is checked by the gate like any other pose."""
    p = plan(cells, current, goal, inflation, poly, goal_yaw_tol, max_states)
    if p and abs(G.wrap(goal[2] - p[-1][2])) > 1e-9: p = list(p) + rotation(p[-1], goal[2])
    return p
