"""EvidenceMap with the observation heading uncertainty (Codex MISSION-SIM-CLAUDE-20261207-01 existing R3 / Lv3 L3-46 R3).

carry_rules_v2 is not changed (31c4485c). This subclass only adds, for every seen cell, the lateral error that the heading
uncertainty of the observation causes at that cell: yaw_unc_rad x slant_m (slant = camera-to-cell distance). The carry gate
grows its outline by the largest such value among the cells it uses.

How the heading uncertainty reaches camera_floor: look_around_rules_v1.LookSession.frame (unchanged) calls camera_floor with
the v2 arguments only, so the caller first states the heading uncertainty FOR THAT FRAME TIME: set_heading_unc(stamp, yaw).
camera_floor uses it only for a frame with exactly that stamp. Unknown (never set, other stamp, NaN, negative, above
YAW_UNC_MAX_RAD) -> the frame adds nothing (the cells stay unseen). Nothing is guessed. Values are nominal, not measured.
"""
import math

import carry_rules_v2 as C

YAW_UNC_MAX_RAD = math.radians(5.)      # an observation with a worse heading is not used at all (nominal bound)


class EvidenceMapV3(C.EvidenceMap):
    def __init__(self, revision, contract):
        super().__init__(revision, contract)
        self.seen_yaw = {}              # cell -> yaw_unc_rad * slant_m of the observation that is kept in self.seen
        self.seen_src = {}              # cell -> (frame stamp, yaw_unc_rad, slant_m) that produced seen_yaw (S1)
        self._heading = None            # (stamp, yaw_unc_rad) stated for one frame

    def set_heading_unc(self, stamp, yaw_unc_rad):
        ok = C._finite(stamp) and C._nonneg(yaw_unc_rad) and yaw_unc_rad <= YAW_UNC_MAX_RAD
        self._heading = (float(stamp), float(yaw_unc_rad)) if ok else None

    def camera_floor(self, cells_with_slant, stamp, revision, depth_calibrated=False, plane_fit_ok=False,
                     contract=None, pose_unc_m=None):
        """Codex 재검토 S1: the heading term is written only for cells whose seen entry THIS frame actually adopted, from
        that cell's own valid slants (the same filter v2 uses). Several entries for one cell in one frame -> the largest
        valid slant (conservative). Rejected entries (negative / zero / too far / NaN slant) never touch the metadata."""
        h = self._heading
        if h is None or not C._finite(stamp) or float(stamp) != h[0]:
            # still run the v2 checks (stopped / revision / contract) but count nothing
            return super().camera_floor([], stamp, revision, depth_calibrated, plane_fit_ok, contract, pose_unc_m)
        cells = list(cells_with_slant); before = dict(self.seen)
        n = super().camera_floor(cells, stamp, revision, depth_calibrated, plane_fit_ok, contract, pose_unc_m)
        far = {}
        for c, slant in cells:
            if not (isinstance(slant, (int, float)) and math.isfinite(slant)                 # exactly the v2 filter
                    and 0 < slant <= C.DEPTH_TRUST_SLANT_M): continue
            c = C._cell(c); far[c] = max(far.get(c, 0.), float(slant))
        for c, sl in far.items():
            e = self.seen.get(c)
            if e is not None and e is not before.get(c):                  # this frame's observation is the one kept
                self.seen_yaw[c] = h[1] * sl; self.seen_src[c] = (e[0], h[1], sl)
        return n

    def obs_heading_term(self, cells):
        """Largest yaw_unc x slant among `cells`; None (-> the gate stops) if any cell has no value, a value that is not a
        finite non-negative number, or a value whose source (frame stamp, yaw, slant) does not match the kept seen entry."""
        out = 0.
        for c in cells:
            v = self.seen_yaw.get(c); src = self.seen_src.get(c); e = self.seen.get(c)
            if v is None or src is None or e is None or not C._finite(v) or v < 0: return None
            if src[0] != e[0] or not math.isclose(v, src[1] * src[2], rel_tol=0., abs_tol=1e-12): return None
            if not (0 < src[2] <= C.DEPTH_TRUST_SLANT_M and 0 <= src[1] <= YAW_UNC_MAX_RAD): return None
            out = max(out, v)
        return out
