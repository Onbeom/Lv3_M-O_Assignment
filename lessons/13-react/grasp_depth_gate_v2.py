"""K2 grasp gate v2 (Lv3 L3-34 K2', 2026-12-06): grip depth limit per (item, posture, grasp angle phi_g).
v1 grasp_depth_gate.py (16a42eab, pokeball standing <= 5 mm, phi_g 0 assumption) stays byte-unchanged.

Source: artifacts/d5_drop_contract_v1_run2/m3/k2p.json (sha b7a7a3c4) + grasp_feasibility.json (sha d33be3f4), nominal
URDF, drive_v2 carry pose with j1 +-1.0, item-robot clearance >= 10 mm and item-fingers check (k2p 'pass').
LIMIT_MM = deepest evaluated depth (0/5/10/20 mm toward the palm) such that it and every shallower evaluated depth pass.
Only grasp-feasible combos (nominal IK n_ok > 0) are listed. Excluded on purpose:
  - standing with phi_g != 0 (Lv3 L3-34: standing .8 not used; D5 front entrance needs phi_g 0, L3-34 sec.4-1),
  - pokeball neck grasp (0.6 mm at depth 0), lying phi_g .8 for coke/pokeball/choco37 (fails at depth 0),
  - chocoemong standing: phi_g 0 is not grasp-feasible at grip fraction .80 (n_ok 0) -> no allowed grasp (N1 design).
PHI_TOL_RAD: nominal tolerance around the evaluated grid angle; the final value is to be pre-registered with the
standing phi_g 0 grasp contract (L3-34 N1 iv). Anything not listed or not evidenced -> reject.
Pure function, no device. Not connected to any operational path (C6)."""
import math

PHI_TOL_RAD = .05                  # PLACEHOLDER (Lv3 L3-35 O3): not an operational value until standing_h0_v1 (iv)
SOURCE = dict(k2p='artifacts/d5_drop_contract_v1_run2/m3/k2p.json', k2p_sha256_12='b7a7a3c401ee',
              grasp_feasibility_sha256_12='d33be3f4d483', clearance_min_m=.010, pose='drive_v2 j1 +-1.0, nominal')
# (item, posture, phi_g) -> max depth toward palm (mm)
LIMIT_MM = {
    ('coke250', 'standing', 0.0): 20,
    ('pokeball_soda220', 'standing', 0.0): 5,
    ('coke250', 'lying', 1.0): 0, ('coke250', 'lying', 1.2): 10,
    ('pokeball_soda220', 'lying', 1.0): 0, ('pokeball_soda220', 'lying', 1.2): 10,
    ('chocoemong190_50y', 'lying', 0.8): 0, ('chocoemong190_50y', 'lying', 1.0): 10, ('chocoemong190_50y', 'lying', 1.2): 20,
    ('chocoemong190_37y', 'lying', 1.0): 5, ('chocoemong190_37y', 'lying', 1.2): 10,
}


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _base(item, orient):
    s = str(item)
    if s.startswith('pokeball_soda220'): return 'pokeball_soda220'
    if s.startswith('coke250'): return 'coke250'
    if s.startswith('chocoemong190'):
        return 'chocoemong190_' + orient if orient in ('50y', '37y') else None
    return s


def check(item, posture, phi_g=None, depth_toward_palm_m=None, orient=None, neck=False):
    """item: product key (label variants mapped). posture 'standing'|'lying'. phi_g: grasp tool angle (rad, 0 =
    horizontal, positive = pointing down). orient: chocoemong side between the fingers ('50y' | '37y').
    depth_toward_palm_m: item centre behind the end_effector point toward the palm (>= 0 deeper). -> dict(ok, reason)."""
    if neck is not False: return dict(ok=False, reason='neck_grasp_not_allowed')
    b = _base(item, orient)
    if b is None: return dict(ok=False, reason='chocoemong_orientation_unknown')
    if posture not in ('standing', 'lying'): return dict(ok=False, reason='posture_unknown')
    if not _num(phi_g): return dict(ok=False, reason='phi_g_unknown')
    if not _num(depth_toward_palm_m): return dict(ok=False, reason='grip_depth_unknown')
    keys = [k for k in LIMIT_MM if k[0] == b and k[1] == posture and abs(phi_g - k[2]) <= PHI_TOL_RAD + 1e-12]
    if not keys: return dict(ok=False, reason='combo_not_allowed')
    lim = LIMIT_MM[keys[0]] / 1000.
    if depth_toward_palm_m > lim + 1e-12: return dict(ok=False, reason='grip_depth_exceeds_%.3f' % lim)
    return dict(ok=True, reason='depth_ok', limit_m=lim, combo=list(keys[0]))
