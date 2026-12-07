"""Measured gripper model v2 (Lv3 L3-49 K2-c, L3-50 Q3 c range, L3-51 R4). Pure geometry, no ROS / FCL call.

Replaces, FOR THE NEXT GRASP CALCULATIONS ONLY, the URDF finger contact model (parallel inner faces 80 mm at joint .019,
'closed' = joint .010 / 62 mm). Earlier runs are NOT recomputed; they carry OLD_MODEL_LABEL (marker file only).

Inputs (user measurements 2026-12-07, caliper, power off; artifacts/user_measurements_20261207/gripper_A1.json):
  max open: pad TIP gap 72.5 mm, pad ROOT gap 56 mm (taper 8.25 mm per side over the 36.5 mm pad = 12.7 deg)
  fully closed: 17 mm (pad tip); pad 36.5 (along the finger) x 14 (width), 1.3 mm proud of the finger
  finger tip protrudes beyond the pad end by c in [0, 2) mm (user: 'less than 2 mm', no exact value)
  contact: closing stops where the item is (both pads touch 30 / 50 mm faces) -> contact = 'closes until the item width'
Frame: link5 (x along the gripper, y = finger travel, z = pad width), same as the URDF. Assumptions (NOT measured, stated):
  A1 finger tip x = URDF mesh tip .0817 + .065 = .1467 m in link5 (finger length from the joint not measured)
  A2 pad centred on z = 0 (width +-.007), fingers symmetric about y = 0 (user: symmetric)
  A3 the taper is kept while closing (rigid translation of each finger); the closed 17 mm is the pad-tip gap.
     -> modelled closed root gap .5 mm; where the real fingers touch first when closing empty is not measured
  A4 finger body behind the pad (1.3 mm back) continues to the tip with the same taper; finger z half-height at the tip
     .0122 m (URDF mesh), used only for the floor check
Rules
  G1 c must satisfy 0 <= c < C_MAX (2 mm). C_Z2 = 2 mm (worst side) is the default for floor (Z2) decisions (L3-50 Q3).
  G2 lateral clearance at max open = per side (gap(x) - width) / 2 at the pad tip and root (A1 table reproduced).
  G3 usable pad length from the tip for an item of width w = where the max-open gap >= w + 2 x margin.
  G4 close_on(w): travel until the first pad point touches (the narrowest point, i.e. the root for a parallel item);
     reachable only if that travel <= TRAVEL_MAX; the tip gap at contact is reported.
  G5 tip_lowest_z(T_world_link5, travel, c): lowest finger point in the world; Z2 passes only if >= floor + margin.
"""
import math

import numpy as np

SOURCE = 'artifacts/user_measurements_20261207/gripper_A1.json (user 2026-12-07) + user 2026-12-07 c < 2 mm'
OLD_MODEL_LABEL = '구 그리퍼 모형(URDF 평행 80 mm, 닫힘=관절 .010)'
TIP_GAP_OPEN = .0725
ROOT_GAP_OPEN = .056
CLOSED_TIP_GAP = .017
PAD_LEN = .0365
PAD_WIDTH = .014
PAD_PROUD = .0013
C_MAX = .002                                   # exclusive upper bound (user: less than 2 mm)
C_Z2 = .002                                    # worst side for floor decisions (L3-50 Q3); never above C_MAX in use
FINGER_TIP_X = .0817 + .065                    # A1 (URDF), link5
FINGER_Z_HALF_TIP = .0122                      # A4 (URDF mesh)
TRAVEL_MAX = (TIP_GAP_OPEN - CLOSED_TIP_GAP) / 2   # per finger, .02775 m
TAPER_PER_SIDE = (TIP_GAP_OPEN - ROOT_GAP_OPEN) / 2  # .00825 m over PAD_LEN
TAPER_DEG = math.degrees(math.atan2(TAPER_PER_SIDE, PAD_LEN))
LATERAL_MARGIN = .003                          # the 'pass 3' margin used in the A1 table (nominal)


def _c_ok(c): return isinstance(c, (int, float)) and not isinstance(c, bool) and math.isfinite(c) and 0 <= c <= C_MAX


def check_c(c):
    """G1. C_Z2 (= C_MAX) is accepted as the worst-side value; anything above, negative or not finite is refused."""
    if not _c_ok(c): raise ValueError(f'c outside [0, {C_MAX}] m (user: less than 2 mm)')
    return float(c)


def pad_x_range(c):
    """Pad along x in link5: [root, tip end] = [tip - c - PAD_LEN, tip - c]."""
    c = check_c(c); x1 = FINGER_TIP_X - c
    return x1 - PAD_LEN, x1


def half_gap(x, travel, c):
    """Inner pad-face half gap (m) at link5 x, after `travel` closing per finger (A3 taper kept). Outside the pad -> None."""
    x0, x1 = pad_x_range(c)
    if not (x0 - 1e-12 <= x <= x1 + 1e-12): return None
    if not (0 <= travel <= TRAVEL_MAX + 1e-12): raise ValueError('travel outside [0, TRAVEL_MAX]')
    return ROOT_GAP_OPEN / 2 + (x - x0) / PAD_LEN * TAPER_PER_SIDE - travel


def lateral_clearance(width):
    """G2: per-side clearance at max open, at the pad tip and root, with and without LATERAL_MARGIN (m)."""
    tip, root = (TIP_GAP_OPEN - width) / 2, (ROOT_GAP_OPEN - width) / 2
    return dict(tip=tip, root=root, tip_after_margin=tip - LATERAL_MARGIN, root_after_margin=root - LATERAL_MARGIN)


def usable_pad_from_tip(width, margin=LATERAL_MARGIN):
    """G3: pad length (m) measured from the pad tip end where the max-open gap >= width + 2 margin. 0 if none."""
    need = (width / 2 + margin - ROOT_GAP_OPEN / 2) / TAPER_PER_SIDE * PAD_LEN      # distance from the root
    if need <= 0: return PAD_LEN
    return max(0., PAD_LEN - need)


def close_on(width, c=C_Z2, depth_from_tip=None):
    """G4: close on a parallel-faced item of `width` (m) centred between the fingers. depth_from_tip: how far the item
    reaches into the pad from the tip end (None = the whole pad). Returns travel, tip gap at contact, contact point and
    whether the closing range covers it."""
    x0, x1 = pad_x_range(c)
    xin = x0 if depth_from_tip is None else max(x0, x1 - depth_from_tip)           # innermost pad point over the item
    if xin > x1: return dict(contact=False, reason='item_not_between_pads')
    h0 = half_gap(xin, 0., c)
    travel = h0 - width / 2
    if travel < 0: return dict(contact=False, reason='item_wider_than_gap_at_insertion', needed_m=-travel)
    ok = travel <= TRAVEL_MAX + 1e-12
    return dict(contact=ok, reason='ok' if ok else 'closing_range_exhausted', travel=travel,
                tip_gap_at_contact=TIP_GAP_OPEN - 2 * travel, contact_x=xin,
                contact_point='root' if depth_from_tip is None else 'innermost_inserted')


def finger_corners(side, travel, c):
    """Finger region from the pad root to the finger tip (pad and the c tip), link5, 8 corners. side +1 left / -1 right.
    Inner face = pad face (A3 taper); outer face 1 cm out (only the inner and lower edges matter for the checks)."""
    x0, x1 = pad_x_range(c); out = []
    for x in (x0, FINGER_TIP_X):
        h = half_gap(min(x, x1), travel, c)
        for y in (h, h + .010):
            for z in (-FINGER_Z_HALF_TIP, FINGER_Z_HALF_TIP):
                out.append((x, side * y, z))
    return np.array(out)


def tip_lowest_z(T_world_link5, travel, c=C_Z2):
    """G5: lowest world z of both finger regions (incl. the c tip)."""
    T = np.asarray(T_world_link5, float)
    pts = np.vstack([finger_corners(s, travel, c) for s in (1, -1)])
    return float((pts @ T[:3, :3].T + T[:3, 3])[:, 2].min())


def pad_end_height_when_tip_on_floor(pitch_down_rad, c):
    """c sensitivity aid: gripper pointing down at `pitch_down_rad` from horizontal with the finger tip just touching the
    floor -> height (m) of the pad end (lowest contact point) above the floor = c x sin(pitch)."""
    return check_c(c) * math.sin(pitch_down_rad)


def c_sensitivity(widths=(.037, .050, .0525, .0584), pitches_deg=(90., 60., 45., 30.), cs=(0., .0005, .001, .0015, .002)):
    """Table for the L3 report (range sensitivity, not a measurement)."""
    rows = []
    for c in cs:
        for p in pitches_deg:
            rows.append(dict(c_mm=round(c * 1e3, 2), pitch_deg=p,
                             pad_end_above_floor_mm=round(pad_end_height_when_tip_on_floor(math.radians(p), c) * 1e3, 3)))
    lat = {f'{w * 1e3:.1f}': {k: round(v * 1e3, 3) for k, v in lateral_clearance(w).items()} for w in widths}
    use = {f'{w * 1e3:.1f}': round(usable_pad_from_tip(w) * 1e3, 2) for w in widths}
    return dict(c_rows=rows, lateral_mm=lat, usable_pad_from_tip_mm=use,
                note='c only moves the pad end up from the floor by c x sin(pitch); lateral / usable pad do not depend on c')
