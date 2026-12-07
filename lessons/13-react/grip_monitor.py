"""Gripper hold/loss judgement (L3-28 Q4, condition C4). Pure logic: no ROS, no device.

held   = G1 and (G2 or G3)            -> 'held' / 'missed' / 'unknown'
lost   = G4 during carry, sampled every MONITOR_PERIOD_S
placed = G5 (new observation of the item inside the bin; given by the caller)
G6 (colour image of the jaws) is not used until one real photo confirms the jaws are visible.
Until thresholds are measured on the real robot (empty jaws + 3 items once each), THRESHOLDS stay None,
judge_hold returns 'unknown' and carry is refused. A crushed thin item can look fully closed (G1 false) and is
treated as 'missed' -> stop (fail-safe, accepted limitation).
OpenCR control table: present_position 240, present_velocity 260, present_current 272, goal_current 340 (=80).
Whether these reach ROS is a Pi check item.
"""
MONITOR_PERIOD_S = .1
THRESHOLDS = dict(
    closed_position=-.0075,      # G1: rad, existing pi_pick_ik held_gripper; stopped above this = not fully closed
    current_hold_ma=None,        # G2: measured later
    position_error_rad=None,     # G3: measured later
    slip_rad=None,               # G4: closing movement during carry
    current_drop_ma=None,        # G4: current falling below this during carry
)


def judge_hold(position, current_ma, position_error, velocity, th=THRESHOLDS):
    if any(th[k] is None for k in ('current_hold_ma', 'position_error_rad')):
        return 'unknown'
    g1 = position > th['closed_position'] and abs(velocity) < 1e-3
    g2 = current_ma >= th['current_hold_ma']
    g3 = abs(position_error) >= th['position_error_rad']
    if not g1: return 'missed'
    return 'held' if (g2 or g3) else 'unknown'


def carry_allowed(hold_state):
    return hold_state == 'held'


class CarryMonitor:
    """Feed one sample per MONITOR_PERIOD_S. A gap longer than 2 periods is itself a loss (no silent blind spot)."""
    def __init__(self, start_position, start_stamp, th=THRESHOLDS):
        if th['slip_rad'] is None or th['current_drop_ma'] is None:
            raise ValueError('G4 thresholds not measured: carry refused')
        self.th, self.p0, self.last = th, start_position, start_stamp

    def sample(self, position, current_ma, stamp):
        if stamp - self.last > 2 * MONITOR_PERIOD_S: return 'lost_sample_gap'
        self.last = stamp
        if self.p0 - position > self.th['slip_rad']: return 'lost_slip'
        if current_ma < self.th['current_drop_ma']: return 'lost_current'
        return 'ok'
