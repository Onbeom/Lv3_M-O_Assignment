"""Lv3 L3-36 (Q1~Q3, V1~V6) + L3-35 (P1~P4): D5 drop contract run3 — tutor bin dims, T tilted insert, J3 tolerance,
two-stage check (stage 1 floor depth visibility). Model only: no ROS, no device, no GPU, operational=False.

d5_drop_contract_v1.py (c43a73c6.. / fbfda0e2..) is imported and NEVER modified. Its module-global PREREG is replaced
in memory by PREREG below (bin dims, candidates), so the v1 geometry/FCL helpers read the v2 values. Worker processes
are forked after the replacement.

Stages (python3 d5_drop_contract_v2.py RUN_DIR STAGE):
  prereg  write RUN_DIR/prereg.json (new folder). Records the SHA of this file, v1, and the path rule file
          nav_cfg/real_maps/d5_drop_path_v2.py (Lv3 P4: rule file before ik/fcl/tag; editing either -> close run, new run).
  m3      copy m3/ from the run2 folder (items, phi_g, depths, k2 offsets, e1 unchanged; bin not used) + SOURCE.txt
  ik      F (front entrance, standing h0 + lying choco), T (tilted insert, lying coke/pokeball g 1.0/1.2 x pd), W (reference)
  fcl     whole drop sequence FCL (lidar 75/83/91), nominal every .02 d + robustness corners (psi +-.2, e +-.06)
          + J3 tolerance box corners per passing nominal row (largest passing level)
  tag     condition 4 at the drop stance (tag + floor footprint), tutor depth only
  stage1  Lv3 P3: from every tag+floor-ok drop stance, back straight along the heading to d1 in [.10, .30] (.02):
          is the drop footprint on the bin floor visible (depth) from drive_v2 centre / look+- ?

T (tilted insert, user-accepted 2026-12-06 Q2, Lv3 L3-36 V1~V6):
  lying item gripped at the middle with tool angle g (item axis radial, horizontal). At the bin the tool angle is pd < g,
  so the item axis rises by a = g - pd toward the bin (lower end toward the robot, upper end inside the bin).
  Sequence: drive_v2 -(joint-linear, every joint and the tool angle <= .05 rad per sample)-> q_in (item lowest point
  lip + .02) -(vertical, pd fixed)-> q_low (lowest point floor + .02; lower end >= .01 inside the lip, V2) -> open ->
  item drops .02 and tips about its lowest rim point P onto the bin floor (arc sampled; walls/lip/back must clear,
  final lying pose inside the interior with margin, V2) -> vertical lift -> drive_v2.
  Post-release behaviour (bounce/slide/dynamic tipping) is NOT modelled (V3): evidence grade below F.
"""
import hashlib, json, math, shutil, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import d5_drop_contract_v1 as C1

SCHEMA = 'd5_drop_contract_v2'
RUN2 = REPO / 'artifacts/d5_drop_contract_v1_run2'
PATH_RULE_FILE = HERE / 'nav_cfg/real_maps/d5_drop_path_v2.py'

PREREG = json.loads(json.dumps(C1.PREREG))          # deep copy of v1 values, then the v2 changes
PREREG.update(
    schema=SCHEMA + '_prereg',
    source='Lv3 L3-36 conditional approval (Q1~Q5, V1~V6) + L3-35 P1~P4; user decisions 2026-12-06 (all three accepted)',
    bin=dict(outer_depth_m=[.196], outer_width_m=.246, wall_m=.003, floor_m=.003, lip_h_m=.025,
             wall_h_m=[.16], placement_depth_m=.196, collision_wall_h_m=.16, collision_depth_m=.196,
             tag=dict(size_m=.060, centre_h_m=.100, ids={'can': 30, 'pet': 31, 'pack': 32}),
             source='user_adopted_tutor_model (2026-12-06, not re-measured): depth .196, walls .160, lip .025; '
                    'run2 used placement depth .16 / walls .195 (reference only)'),
    cand_F=dict(front_x_cases=[.069, .125], d_m=[0., .25, .01], psi=[-.20, -.10, 0., .10, .20], e_m=[-.06, -.03, 0., .03, .06],
                combos='standing phi_g 0 (h0, coke/pokeball, + pokeball neck reference) and lying chocoemong (g .8/1.0/1.2); '
                       'every grasp-feasible combo is evaluated, adoption per user Q1 + Lv3'),
    cand_T=dict(items=['coke250', 'pokeball_soda220'], g=[1.0, 1.2], pd=[0., .1, .2, .3, .4, .5],
                front_x_cases=[.069, .125], d_m=[0., .25, .01], psi=[-.20, -.10, 0., .10, .20], e_m=[-.06, -.03, 0., .03, .06],
                tool_step_max_rad=.05, arc_samples=6, arc_wall_min_m=.003, final_margin_m=.01,
                grade='nominal; post-release behaviour unmodelled -> real test required (Lv3 V3), grade below F'),
    cand_TL=dict(same_as='cand_T', lean=True,
                 rule='T, but the tipping item may stop leaning on the inner back wall (first contact angle); arc before '
                      'contact must clear walls >= .003; final leaning pose inside the bin footprint. Informational '
                      '(Lv3 V2 counts back-wall contact as failure); static stability of the lean not modelled',
                 grade='reference below T'),
    cand_W=dict(front_x_cases=[.069], d_m=[0., .25, .01], psi=[0.], e_m=[0.], note='reference only (Lv3 Q3), not a candidate'),
    j3_tol_levels=[dict(e=.02, psi=math.radians(3.)), dict(e=.015, psi=.05), dict(e=.01, psi=.025)],
    j3_rule='per passing nominal drop row: the largest level whose 4 corners (psi +-, e +-) pass IK+FCL is its J3 '
            'tolerance (Lv3 P2 min(.02 m, 3 deg, FCL-verified)); none -> 0 (strict path excludes it)',
    stage1=dict(d1_m=[.10, .30, .02], poses=['centre', 'look+', 'look-'],
                rule='drop footprint corners on the bin floor inside the image (40 px inset), not self-masked, not wall-blocked '
                     '(same as the tag stage floor rule); straight back along the heading from the drop stance'),
    docking=dict(front_x_m=.069, pad_m=.02, rule='straight only, cells seen at stage 1; nominal only, no real use before D4 (Lv3 P1)'),
    m3_source='copied from artifacts/d5_drop_contract_v1_run2/m3 (identical m3 parameters; bin not used by m3)',
)
C1.PREREG = PREREG                                  # in-memory only: v1 helpers now read the v2 parameters


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def prereg_sha(): return hashlib.sha256(json.dumps(PREREG, sort_keys=True).encode()).hexdigest()


def check_run(run):
    p = Path(run) / 'prereg.json'
    if not p.exists(): raise SystemExit('prereg.json missing')
    d = json.loads(p.read_text())
    if d['prereg_sha256'] != prereg_sha(): raise SystemExit('PREREG changed after pre-registration: new run folder')
    for k, f in (('script_sha256', __file__), ('v1_sha256', C1.__file__), ('path_rule_sha256', PATH_RULE_FILE)):
        if d[k] != sha(f): raise SystemExit(f'{k} changed after pre-registration: close this run, open a new one (Lv3 P4)')
    return d


# ---------------------------------------------------------------- combos
def combos_F():
    out = []
    for c in C1.combos():
        if c['posture'] == 'standing' and c['phi_g'] != 0.: continue          # standing: h0 only (Lv3 L3-34 N1, user Q1)
        out.append(c)
    return out


def combos_T():
    T = PREREG['cand_T']
    return [dict(item=it, posture='lying', phi_g=g, frac=PREREG['standing_frac'], pd=pd, mode='T')
            for it in T['items'] for g in T['g'] for pd in T['pd']]


def tkey(c): return f"{c['item']}/lying/g{c['phi_g']:.1f}/pd{c['pd']:.1f}"


def key(c): return tkey(c) if c.get('mode') == 'T' else C1.ckey(c)


# ---------------------------------------------------------------- T geometry
def item_L(c): return C1.item_local(PREREG['items'][c['item']], 'lying', c['phi_g'], c['frac'], 0.)


def place_ik_T(c, st, target_xy, lowest_z):
    """Tool angle pd; item footprint centre at target_xy (bin frame), lowest item point at lowest_z."""
    import arm_ik
    it = PREREG['items'][c['item']]; L = item_L(c); R = C1.rot_y(c['pd'])
    cen = R @ L[:3, 3]; pts = (C1.item_points(it) @ L[:3, :3].T + L[:3, 3]) @ R.T
    tb = C1.to_base((target_xy[0], target_xy[1], 0.), st)
    l1 = C1.link1_xyz(); ax = l1[0] + arm_ik.SHOULDER[0]
    bx, by = tb[0] - ax, tb[1] - l1[1]; rc = math.hypot(bx, by); bear = math.atan2(by, bx)
    r_ee = rc - cen[0]
    if r_ee <= .05 or abs(cen[1]) > 1e-9: return None
    ee = (ax + r_ee * math.cos(bear), l1[1] + r_ee * math.sin(bear), lowest_z - pts[:, 2].min())
    return C1.ik_ee(ee, c['pd'])


def item_bin_pts(c, q, st):
    it = PREREG['items'][c['item']]; T = C1.ee_T(q) @ item_L(c); Tb = C1.base_to_bin_T(st)
    w = (C1.item_points(it, 48) @ T[:3, :3].T + T[:3, 3]) @ Tb[:3, :3].T + Tb[:3, 3]
    return w, Tb @ T


def fall_setup(c, T_rel_bin):
    """Item (4x4, bin frame) at release -> drops to the floor; returns (T_dropped, pivot P, rotation axis, tilt angle above
    horizontal). Rotating about the axis through P by +t lowers the upper end (tips away from the robot)."""
    it = PREREG['items'][c['item']]; b = PREREG['bin']
    T = T_rel_bin.copy(); pts = C1.item_points(it, 48) @ T[:3, :3].T + T[:3, 3]
    T[2, 3] -= pts[:, 2].min() - b['floor_m']
    a = T[:3, 2].copy()
    if a[2] < 0: a = -a                                # axis pointing to the upper end
    ang = math.atan2(a[2], math.hypot(a[0], a[1]))
    pts = C1.item_points(it, 48) @ T[:3, :3].T + T[:3, 3]; P = pts[np.argmin(pts[:, 2])]
    u = np.array([a[0], a[1], 0.]) / math.hypot(a[0], a[1])
    axis = np.cross([0., 0., 1.], u); axis /= np.linalg.norm(axis)
    return T, P, axis, ang


def fall_pose(T, P, axis, t):
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    Rk = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K
    Tk = np.eye(4); Tk[:3, :3] = Rk @ T[:3, :3]; Tk[:3, 3] = Rk @ (T[:3, 3] - P) + P
    return Tk


def fall_poses(c, T_rel_bin, n, stop=None):
    """[(T_k, angle above horizontal)] from the dropped pose (k=0) to t_end (k=n): t_end = full tilt (lying) or stop."""
    T, P, axis, ang = fall_setup(c, T_rel_bin); te = ang if stop is None else stop
    return [(fall_pose(T, P, axis, te * k / n), ang - te * k / n) for k in range(n + 1)], ang


def lean_stop(c, T_rel_bin, x_back):
    """TL: tipping angle at which the item first reaches x_back (inner back face); None if it never does."""
    it = PREREG['items'][c['item']]; T, P, axis, ang = fall_setup(c, T_rel_bin)
    xm = lambda t: float((C1.item_points(it, 48) @ fall_pose(T, P, axis, t)[:3, :3].T + fall_pose(T, P, axis, t)[:3, 3])[:, 0].max())
    if xm(ang) <= x_back: return None
    if xm(0.) >= x_back: return 0.
    lo, hi = 0., ang
    for _ in range(40):
        mid = (lo + hi) / 2
        if xm(mid) < x_back: lo = mid
        else: hi = mid
    return lo


def joint_path_tool(qa, qb, step):
    n = max(1, math.ceil(max(max(abs(a - b) for a, b in zip(qa, qb)), abs(sum(qa[1:]) - sum(qb[1:]))) / step))
    return [[a + (b - a) * i / n for a, b in zip(qa, qb)] for i in range(n + 1)]


def drop_sequence_T(c, st, x_c, y_c, lean=False):
    P = PREREG; dr = P['drop']; b = P['bin']; TT = P['cand_T']; js = dr['joint_step_max_rad']
    z_rel = b['floor_m'] + dr['release_above_floor_m']; z_pass = b['lip_h_m'] + dr['lip_clear_m']
    q_in = place_ik_T(c, st, (x_c, y_c), z_pass)
    if q_in is None: return False, 'ik_in', None
    import drive_pose_contract_v2 as D2
    c0 = list(D2.CENTER_LOGICAL); L = item_L(c)
    seq = [('to_in', q, dr['grip_closed'], C1.ee_T(q) @ L, None) for q in joint_path_tool(c0, q_in, TT['tool_step_max_rad'])]
    prev = q_in; n = max(1, math.ceil((z_pass - z_rel) / dr['cart_step_m']))
    for i in range(1, n + 1):
        q = place_ik_T(c, st, (x_c, y_c), z_pass + (z_rel - z_pass) * i / n)
        if q is None: return False, 'ik_lower', None
        if max(abs(a - bb) for a, bb in zip(q, prev)) > js: return False, 'joint_jump_lower', None
        seq.append(('lower', q, dr['grip_closed'], C1.ee_T(q) @ L, None)); prev = q
    q_low = prev
    fo = C1.footprint_ok(c, q_low, st)
    if fo['mx'] < -1e-9 or fo['my'] < -1e-9: return False, 'footprint', None
    w, T_bin = item_bin_pts(c, q_low, st)
    for g in dr['grip_open']: seq.append(('open', q_low, g, C1.ee_T(q_low) @ L, None))
    x0, x1, y0, y1 = C1.interior(); m = TT['final_margin_m'] - dr['side_margin_m']   # interior() already has side_margin
    x_back = b['placement_depth_m'] - b['wall_m'] - TT['arc_wall_min_m']
    stop = lean_stop(c, T_bin, x_back) if lean else None
    if lean and stop is not None and stop <= 0.: return False, 'lean_at_release', None
    fall, ang = fall_poses(c, T_bin, TT['arc_samples'], stop)
    Tfin = fall[-1][0]; it = P['items'][c['item']]
    fin = C1.item_points(it, 48) @ Tfin[:3, :3].T + Tfin[:3, 3]
    xlim = x_back + 1e-6 if stop is not None else x1 - m
    if fin[:, 0].min() < x0 + m or fin[:, 0].max() > xlim or fin[:, 1].min() < y0 + m or fin[:, 1].max() > y1 - m:
        return False, 'fall_final_outside', None
    Bb = np.linalg.inv(C1.base_to_bin_T(st)); go = dr['grip_open'][-1]
    for Tk, a in (fall[1:-1] if stop is not None else fall[1:]):     # TL: the last pose touches the back wall by design
        seq.append(('fall', q_low, go, None, Bb @ Tk))
    T_rest = Bb @ Tfin; ee0 = C1.ee_T(q_low)[:3, 3]; lift = z_pass - z_rel
    n = max(1, math.ceil(lift / dr['cart_step_m']))
    for i in range(1, n + 1):
        q = C1.ik_ee(ee0 + [0, 0, lift * i / n], c['pd'])
        if q is None: return False, 'ik_lift', None
        if max(abs(a - bb) for a, bb in zip(q, prev)) > js: return False, 'joint_jump_lift', None
        seq.append(('lift', q, go, None, T_rest)); prev = q
    seq += [('to_drive', q, go, None, T_rest) for q in C1.joint_path(prev, c0, js)[1:]]
    lower_end_inside_lip = float(w[:, 0].min() - b['wall_m'])
    return True, 'ok', dict(seq=seq, q_in=q_in, q_low=q_low, footprint=fo, tilt_from_vertical_deg=round(90 - math.degrees(ang), 1),
                            lower_end_inside_lip_m=round(lower_end_inside_lip, 4),
                            final=dict(xmin=round(float(fin[:, 0].min()), 4), xmax=round(float(fin[:, 0].max()), 4),
                                       lean_angle_above_horizontal_deg=None if stop is None else round(math.degrees(ang - stop), 1)))


# ---------------------------------------------------------------- generic per-stance solve + FCL
def grid(cand):
    g = PREREG['cand_T' if cand == 'TL' else 'cand_' + cand]; lo, hi, s = g['d_m']
    for fx in g['front_x_cases']:
        for d in np.round(np.arange(lo, hi + 1e-9, s), 3):
            for psi in g['psi']:
                for e in g['e_m']:
                    yield dict(front_x=fx, d=float(d), psi=psi, e=e)


def solve(c, cand, k):
    """Best-margin release target for a stance (search order only). Returns (best|None, reasons)."""
    st = C1.stance('F' if cand in ('T', 'TL') else cand, **k); reasons = {}; cs = []
    dr = PREREG['drop']; b = PREREG['bin']
    if cand == 'W': z = b['collision_wall_h_m'] + dr['w_top_clear_m']
    else: z = b['floor_m'] + dr['release_above_floor_m']
    for y_c in dr['target_y_m']:
        for x_c in C1.x_targets(c):
            q = place_ik_T(c, st, (x_c, y_c), z) if cand in ('T', 'TL') else C1.place_ik(c, st, (x_c, y_c), z)
            if q is None: reasons['ik_low_pre'] = reasons.get('ik_low_pre', 0) + 1; continue
            f = C1.footprint_ok(c, q, st); m = min(f['mx'], f['my'])
            if m < -1e-9: reasons['footprint_pre'] = reasons.get('footprint_pre', 0) + 1; continue
            cs.append((m, x_c, y_c))
    cs.sort(reverse=True)
    for m, x_c, y_c in cs:
        ok, why, res = seq_for(c, cand, st, x_c, y_c)
        reasons[why] = reasons.get(why, 0) + 1
        if ok: return dict(x_c=x_c, y_c=y_c, margin=round(m, 4), n_release_ok=len(cs)), reasons
    return None, reasons


def seq_for(c, cand, st, x_c, y_c):
    if cand in ('T', 'TL'): return drop_sequence_T(c, st, x_c, y_c, lean=(cand == 'TL'))
    return C1.drop_sequence(c, cand, st, x_c, y_c)


def fcl_eval(c, cand, k, x_c, y_c):
    st = C1.stance('F' if cand in ('T', 'TL') else cand, **k)
    ok, why, res = seq_for(c, cand, st, x_c, y_c)
    if not ok: return dict(ok=False, reason=why)
    it = PREREG['items'][c['item']]; Bi = np.linalg.inv(C1.base_to_bin_T(st))
    bins, walls = [], []
    for name, size, cen in C1.bin_boxes():
        T = np.eye(4); T[:3, 3] = cen; blk = (name, C1.box_block(name, size, Bi @ T)); bins.append(blk)
        if name != 'bin_floor': walls.append(blk)
    worst = {}
    def put(kk, v, ph):
        if kk not in worst or v['min_m'] < worst[kk]['min_m']: worst[kk] = dict(v, phase=ph)
    for ph, q, grip, T_item, T_rest in res['seq']:
        extra = list(walls if ph == 'fall' else bins)
        if T_item is not None: extra.append(('item', C1.item_block('item', it, T_item)))
        if T_rest is not None: extra.append(('item', C1.item_block('item', it, T_rest)))
        r = C1.fcl(q, grip, extra)
        for kk, v in r.items():
            if ph == 'open' and kk == 'item_fingers': continue
            if ph == 'fall' and kk == 'item_bin': kk = 'fall_item_walls'
            elif T_rest is not None and kk == 'item_bin': continue
            if T_rest is not None and kk == 'item_fingers': kk = 'released_item_fingers'
            put(kk, v, ph)
    P = PREREG; skip = ('item_fingers', 'body_bin', 'released_item_fingers', 'fall_item_walls')
    crit = {kk: v for kk, v in worst.items() if kk not in skip}
    passed = all(v['min_m'] >= P['fcl_pass_m'] for v in crit.values())
    rf = worst.get('released_item_fingers'); fw = worst.get('fall_item_walls')
    passed = passed and (rf is None or rf['min_m'] >= P['drop']['retract_finger_item_min_m'])
    if cand in ('T', 'TL'): passed = passed and (fw is None or fw['min_m'] >= P['cand_T']['arc_wall_min_m'])
    out = dict(ok=True, passed=bool(passed), worst=worst, n_samples=len(res['seq']),
               footprint={kk: round(v, 4) for kk, v in res['footprint'].items()}, q_low=[round(v, 4) for v in res['q_low']])
    if cand in ('T', 'TL'): out.update(tilt_from_vertical_deg=res['tilt_from_vertical_deg'], lower_end_inside_lip_m=res['lower_end_inside_lip_m'], final=res['final'])
    return out


def all_combos(feas):
    F = [c for c in combos_F() if feas[C1.ckey(c)]['r_ok']]
    T = [c for c in combos_T() if feas[f"{c['item']}/lying/g{c['phi_g']:.1f}"]['r_ok']]
    W = [c for c in C1.combos() if feas[C1.ckey(c)]['r_ok']]
    return dict(F=F, T=T, TL=T, W=W)


# ---------------------------------------------------------------- stages
def stage_prereg(run):
    run = Path(run)
    if run.exists(): raise SystemExit('run folder exists; use a new folder')
    run.mkdir(parents=True)
    import drive_pose_contract_v2 as D2, arm_ik
    from capture_limits_fcl import URDF, BIN
    rec = dict(PREREG, prereg_sha256=prereg_sha(), written_unix=time.time(), script_sha256=sha(__file__), v1_sha256=sha(C1.__file__),
               path_rule_file=str(PATH_RULE_FILE.relative_to(REPO)), path_rule_sha256=sha(PATH_RULE_FILE),
               drive_contract=dict(id=D2.CONTRACT_ID, sha=D2.contract_sha(), centre=list(D2.CENTER_LOGICAL), look_theta=D2.LOOK_THETA_RAD),
               lim_r6=arm_ik.LIM_R6, urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN),
               m3_source_sha256={p.name: sha(p) for p in sorted((RUN2 / 'm3').glob('*.json'))},
               execution_allowed=False, operational=False, adoption='calculation only; contract adoption after results + Lv3')
    (run / 'prereg.json').write_text(json.dumps(rec, indent=1))
    print('prereg', rec['prereg_sha256'][:12])


def stage_m3(run):
    d = check_run(run); out = Path(run) / 'm3'
    shutil.copytree(RUN2 / 'm3', out)
    for p in out.glob('*.json'):
        if sha(p) != d['m3_source_sha256'][p.name]: raise SystemExit('m3 source changed')
    (out / 'SOURCE.txt').write_text(PREREG['m3_source'] + '\n' + json.dumps(d['m3_source_sha256'], indent=1) + '\n')
    print('m3 copied')


def _ik_job(a):
    c, cand, k = a
    best, reasons = solve(c, cand, k)
    return dict(combo=key(c), cand=cand, stance=k, best=best, reasons=reasons)


def stage_ik(run, workers=22):
    check_run(run); out = Path(run) / 'd5'; out.mkdir(exist_ok=True)
    feas = json.loads((Path(run) / 'm3/grasp_feasibility.json').read_text()); cs = all_combos(feas)
    jobs = [(c, cand, k) for cand in ('F', 'T', 'TL', 'W') for c in cs[cand] for k in grid(cand)]
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_ik_job, jobs, chunksize=16))
    summ = {}
    for r in rows:
        kk = f"{r['cand']}|{r['combo']}|front{r['stance']['front_x']}"
        s = summ.setdefault(kk, dict(n=0, ok=0, nominal_ok=[], reasons={}))
        s['n'] += 1
        if r['best']:
            s['ok'] += 1
            if r['stance']['psi'] == 0. and r['stance']['e'] == 0.: s['nominal_ok'].append(r['stance']['d'])
        for x, v in r['reasons'].items(): s['reasons'][x] = s['reasons'].get(x, 0) + v
    (out / 'ik.json').write_text(json.dumps(dict(schema=SCHEMA + '_ik', script_sha256=sha(__file__), n_jobs=len(jobs), summary=summ, rows=rows,
                                                elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: dict(ok=v['ok'], n=v['n'], nominal=v['nominal_ok']) for k, v in summ.items() if v['ok']}, indent=0)[:8000])
    print('elapsed', round(time.time() - t0))


def _fcl_job(a):
    c, cand, k, x_c, y_c, tag = a
    r = fcl_eval(c, cand, k, x_c, y_c)
    return dict(r, combo=key(c), cand=cand, stance=k, x_c=x_c, y_c=y_c, kind=tag)


def _tol_job(a):
    """J3 tolerance: the largest level whose 4 corners pass (solve + FCL at each corner)."""
    c, cand, k = a; res = []
    for lvl in PREREG['j3_tol_levels']:
        allp = True; corners = []
        for sp in (-1, 1):
            for se in (-1, 1):
                kk = dict(k, psi=round(k['psi'] + sp * lvl['psi'], 5), e=round(k['e'] + se * lvl['e'], 5))
                best, _ = solve(c, cand, kk)
                p = bool(best) and fcl_eval(c, cand, kk, best['x_c'], best['y_c']).get('passed', False)
                corners.append(dict(stance=kk, passed=p)); allp = allp and p
                if not allp: break
            if not allp: break
        res.append(dict(level=lvl, passed=allp, corners=corners))
        if allp: break
    tol = next((r['level'] for r in res if r['passed']), None)
    return dict(combo=key(c), cand=cand, stance=k, j3_tol=tol, tried=res)


def stage_fcl(run, workers=22):
    check_run(run); d5 = Path(run) / 'd5'
    ik = json.loads((d5 / 'ik.json').read_text()); feas = json.loads((Path(run) / 'm3/grasp_feasibility.json').read_text())
    cs = all_combos(feas); cmap = {(cand, key(c)): c for cand, L in cs.items() for c in L}
    plan = {}
    for r in ik['rows']:
        if r['best']: plan.setdefault((r['cand'], r['combo'], r['stance']['front_x']), []).append(r)
    jobs = []
    for (cand, combo, fx), rs in plan.items():
        for r in rs:
            st = r['stance']
            if st['psi'] == 0. and st['e'] == 0. and round(st['d'] * 100) % 2 == 0:
                jobs.append((cmap[(cand, combo)], cand, st, r['best']['x_c'], r['best']['y_c'], 'nominal'))
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_fcl_job, jobs))
    cj = []
    for (cand, combo, fx), rs in plan.items():
        good = [x for x in rows if x.get('passed') and x['cand'] == cand and x['combo'] == combo and x['stance']['front_x'] == fx]
        if not good or cand == 'W': continue
        best = max(good, key=lambda x: min(v['min_m'] for kk, v in x['worst'].items() if kk not in ('item_fingers', 'body_bin', 'released_item_fingers', 'fall_item_walls')))
        for psi in (-.20, .20):
            for e in (-.06, .06):
                k = dict(best['stance'], psi=psi, e=e); m = [r for r in rs if r['stance'] == k]
                if m: cj.append((cmap[(cand, combo)], cand, k, m[0]['best']['x_c'], m[0]['best']['y_c'], 'corner'))
    with ProcessPoolExecutor(workers) as ex:
        crow = list(ex.map(_fcl_job, cj))
    tj = [(cmap[(r['cand'], r['combo'])], r['cand'], r['stance']) for r in rows if r.get('passed') and r['cand'] != 'W']
    with ProcessPoolExecutor(workers) as ex:
        trow = list(ex.map(_tol_job, tj))
    summ = {}
    for r in rows:
        kk = f"{r['cand']}|{r['combo']}|front{r['stance']['front_x']}"
        s = summ.setdefault(kk, dict(n=0, passed=[], failed=[], j3_tol={}))
        s['n'] += 1; (s['passed'] if r.get('passed') else s['failed']).append(r['stance']['d'])
    for t in trow:
        kk = f"{t['cand']}|{t['combo']}|front{t['stance']['front_x']}"
        summ[kk]['j3_tol'][str(t['stance']['d'])] = t['j3_tol']
    cs_ = {}
    for r in crow:
        kk = f"{r['cand']}|{r['combo']}|front{r['stance']['front_x']}"; cs_.setdefault(kk, []).append(bool(r.get('passed')))
    for kk, v in cs_.items(): summ[kk]['corners_passed'] = f'{sum(v)}/{len(v)}'
    (d5 / 'fcl.json').write_text(json.dumps(dict(schema=SCHEMA + '_fcl', script_sha256=sha(__file__), n_jobs=len(jobs), summary=summ, rows=rows,
        corners=crow, j3=trow, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0)[:9000]); print('elapsed', round(time.time() - t0))


def _tag_job(a):
    cand, k, combo, xy = a
    r = C1._tag_job(('F' if cand in ('T', 'TL') else cand, k, combo, xy))
    return dict(r, cand=cand)


def stage_tag(run, workers=16):
    check_run(run); d5 = Path(run) / 'd5'; f = json.loads((d5 / 'fcl.json').read_text())
    jobs = [(r['cand'], r['stance'], r['combo'], (r['footprint']['xmin'], r['footprint']['xmax'], r['footprint']['ymin'], r['footprint']['ymax']))
            for r in f['rows'] if r.get('passed')]
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_tag_job, jobs))
    summ = {}
    for r in rows:
        kk = f"{r['cand']}|{r['combo']}|front{r['stance']['front_x']}"
        s = summ.setdefault(kk, dict(n=0, tag=0, floor=0, all_ok=[]))
        s['n'] += 1; s['tag'] += r['tag_ok_both_depths']; s['floor'] += bool(r['floor_ok_any'])
        if r['tag_ok_both_depths'] and r['floor_ok_any']: s['all_ok'].append(r['stance']['d'])
    (d5 / 'tag.json').write_text(json.dumps(dict(schema=SCHEMA + '_tag', script_sha256=sha(__file__), rule=PREREG['tag_rule'], summary=summ,
                                                rows=rows, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0)[:6000])


def stage1_stance(k, d1):
    """Straight back along the heading from drop stance k to stage-1 depth d1."""
    dl = (d1 - k['d']) / math.cos(k['psi'])
    return dict(k, d=round(d1, 4), e=round(k['e'] - dl * math.sin(k['psi']), 5)), dl


def _s1_job(a):
    cand, k, combo, xy = a; lo, hi, st = PREREG['stage1']['d1_m']; out = []
    for d1 in np.round(np.arange(lo, hi + 1e-9, st), 3):
        k1, dl = stage1_stance(k, float(d1))
        if dl <= 0: continue
        r = C1._tag_job(('F' if cand in ('T', 'TL') else cand, k1, combo, xy))
        out.append(dict(d1=float(d1), delta_m=round(dl, 4), floor_ok=bool(r['floor_ok_any']), floor=r['floor']))
    return dict(cand=cand, stance=k, combo=combo, stage1=out)


def stage_stage1(run, workers=16):
    check_run(run); d5 = Path(run) / 'd5'
    f = json.loads((d5 / 'fcl.json').read_text())
    jobs = [(r['cand'], r['stance'], r['combo'], (r['footprint']['xmin'], r['footprint']['xmax'], r['footprint']['ymin'], r['footprint']['ymax']))
            for r in f['rows'] if r.get('passed') and r['cand'] != 'W']
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_s1_job, jobs))
    summ = {}
    for r in rows:
        kk = f"{r['cand']}|{r['combo']}|front{r['stance']['front_x']}"
        summ.setdefault(kk, {})[str(r['stance']['d'])] = [x['d1'] for x in r['stage1'] if x['floor_ok']]
    (d5 / 'stage1.json').write_text(json.dumps(dict(schema=SCHEMA + '_stage1', script_sha256=sha(__file__), rule=PREREG['stage1'], summary=summ,
                                                   rows=rows, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0)[:6000])


if __name__ == '__main__':
    run, stage = sys.argv[1], sys.argv[2]
    dict(prereg=stage_prereg, m3=stage_m3, ik=stage_ik, fcl=stage_fcl, tag=stage_tag, stage1=stage_stage1)[stage](run)
