"""L3-31 K2 grasp gate (12-06): standing pokeball_soda220 may be grasped only if the grip depth toward the palm is
<= MAX_DEPTH_TOWARD_PALM_M (nominal, from artifacts/f4_item_clearance_v1/depth_sweep.json: -5 mm -> 11.6 mm to link3,
-10 mm -> 9.9 mm). No evidence of the depth -> reject. Other items / lying grasps pass this gate (lying priority is not
forced; the candidate generator decides). Pure function, no device. Not connected to any operational path (C6)."""
import math

MAX_DEPTH_TOWARD_PALM_M = .005
GATED = {('pokeball_soda220', 'standing')}
SOURCE = 'f4_item_clearance_v1 depth_sweep (nominal, drive_v2 carry pose)'


def check(item, posture, depth_toward_palm_m=None):
    """item: product key (labels like pokeball_soda220_label/_nolabel are mapped to pokeball_soda220).
    depth_toward_palm_m: how far the item centre sits behind the end_effector point toward the palm (>= 0 deeper).
    Returns dict(ok, reason)."""
    base = 'pokeball_soda220' if str(item).startswith('pokeball_soda220') else str(item)
    if (base, posture) not in GATED:
        return dict(ok=True, reason='not_gated')
    d = depth_toward_palm_m
    if not (isinstance(d, (int, float)) and not isinstance(d, bool) and math.isfinite(d)):
        return dict(ok=False, reason='grip_depth_unknown')
    if d > MAX_DEPTH_TOWARD_PALM_M:
        return dict(ok=False, reason='grip_depth_exceeds_%.3f' % MAX_DEPTH_TOWARD_PALM_M)
    return dict(ok=True, reason='depth_ok')
