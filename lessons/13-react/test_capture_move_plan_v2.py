"""L3-14 C5: checks of the read6 -> B-left move plan files and of the evaluate() rules (model only, fast)."""
import hashlib, json, math, unittest
from pathlib import Path
import capture_limits as CL
import capture_limits_v2 as CL2
import capture_move_plan as P1
import capture_move_plan_v2 as P2

D = Path(__file__).resolve().parents[1].parent / 'artifacts/capture_pose_v2/move_plan_v1'
U, FO = D / 'move_plan_unfold_B.json', D / 'move_plan_fold_B.json'
SNAP_SHA = '4be3424c42cf1418a2d0e7ff08e0bd141750bab4bdcd7be53d4435c3165cc1da'   # actual read6 (user_v12_snapshot_..095527Z)


def lg(t):
    return [P1.to_raw(x) - o for x, o in zip(t, P1.OFFSETS)]


class PlanFiles(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.u, cls.f = json.loads(U.read_text()), json.loads(FO.read_text())

    def test_binding_and_target(self):
        u, f = self.u, self.f
        self.assertTrue(u['ok'] and f['ok'])
        self.assertEqual(u['snapshot_sha256'], SNAP_SHA)
        self.assertEqual(u['fold_plan_sha256'], hashlib.sha256(FO.read_bytes()).hexdigest())
        self.assertEqual((u['envelope_id'], u['envelope_sha256']), (CL2.ENVELOPE_ID_V2, CL.limits_sha(CL2.LIM_CAPTURE_V2)))
        self.assertFalse(u['execution_allowed'])
        self.assertEqual(u['waypoints'][-1], u['target_ticks'])
        self.assertEqual(u['target_ticks'], [P1.to_tick(q + o) for q, o in zip(CL2.B_LEFT_LOGICAL, P1.OFFSETS)])
        self.assertTrue(all(lo <= v <= hi for v, (lo, hi) in zip(lg(u['target_ticks']), CL2.LIM_CAPTURE_V2)))
        self.assertEqual(f['start_ticks'], u['target_ticks']); self.assertEqual(f['waypoints'][-1], u['start_ticks'])

    def test_single_joint_commits_at_most_5_deg(self):
        for p in (self.u, self.f):
            prev = p['start_ticks']
            for w in p['waypoints']:
                moved = [j for j in range(4) if w[j] != prev[j]]
                self.assertEqual(len(moved), 1, (prev, w))
                self.assertLessEqual(abs(w[moved[0]] - prev[moved[0]]), P1.TICK * math.radians(5.) + 1)
                prev = w

    def test_unfold_before_joint1_and_fold_is_reverse(self):
        u, f = self.u, self.f
        j1_moves = [i for i, w in enumerate(u['waypoints']) if w[0] != u['start_ticks'][0]]
        self.assertTrue(all(w[1:] == u['target_ticks'][1:] for w in u['waypoints'][j1_moves[0]:]))   # j2..j4 done first
        self.assertEqual(f['waypoints'][:-1], u['waypoints'][::-1][1:])                             # joint1 back first

    def test_all_lidar_cases_pass_and_current(self):
        r = self.u['orders'][self.u['chosen_order']]
        self.assertEqual(set(r['lidar_cases']), {'lidar_75mm', 'lidar_83mm', 'lidar_91mm'})
        for v in r['lidar_cases'].values():
            self.assertTrue(v['ok']); self.assertGreaterEqual(v['final_min_clearance_m'], CL.MIN_CLEAR_M)
            self.assertGreaterEqual(v['lidar_min_after_release_m'], CL.MIN_CLEAR_M)
        self.assertLessEqual(self.u['max_expected_current_ma'], P1.CURRENT_PLAN_LIMIT_MA)


class EvaluateRules(unittest.TestCase):
    S = [(0, [0, 0, 0, 0], False), (1, [0, 1, 0, 0], True), (1, [0, 2, 0, 0], True), (2, [1, 2, 0, 0], True)]

    def run_rows(self, dists, pens, first_j1=3):
        rows = [({'base_scan~link5': d, 'link2~link3x': .05}, {'base_scan~link5': p}) for d, p in zip(dists, pens)]
        return P2.evaluate(self.S, rows, first_j1)[2]

    def test_separating_contact_released_before_joint1_passes(self):
        self.assertEqual(self.run_rows([-1, -1, .011, .02], [.004, .002, 0, 0]), [])

    def test_penetration_increase_rejected(self):
        self.assertTrue(any('lidar_penetration_increasing' in p for p in self.run_rows([-1, -1, .011, .02], [.002, .003, 0, 0])))

    def test_closing_after_separation_rejected(self):
        self.assertTrue(any('engaged_pair_closing' in p for p in self.run_rows([-1, .006, .004, .02], [.002, 0, 0, 0])))

    def test_lidar_not_released_before_joint1_rejected(self):
        self.assertTrue(any('lidar_not_released_before_joint1' in p for p in self.run_rows([-1, .004, .006, .02], [.002, 0, 0, 0])))

    def test_new_pair_below_clearance_rejected(self):
        rows = [({'base_scan~link5': .05, 'base_link~link4': .05}, {})] * 3 + [({'base_scan~link5': .05, 'base_link~link4': .009}, {})]
        self.assertTrue(any('below_clearance' in p for p in P2.evaluate(self.S, rows, 3)[2]))


    def test_l315_fourth_lidar_pair_at_start_rejected(self):
        rows = [({'base_scan~link5': -1, 'base_scan~link4': -1}, {'base_scan~link5': .002}),
                ({'base_scan~link5': .011, 'base_scan~link4': .011}, {}), ({'base_scan~link5': .02, 'base_scan~link4': .02}, {}),
                ({'base_scan~link5': .02, 'base_scan~link4': .02}, {})]
        self.assertTrue(any(p.get('lidar_start_pair_not_approved') == ['base_scan~link4'] for p in P2.evaluate(self.S, rows, 3)[2]))

    def test_l315_new_lidar_contact_after_start_rejected(self):
        rows = [({'base_scan~link5': .05, 'base_scan~gripper_left_link': .05}, {}),
                ({'base_scan~link5': .05, 'base_scan~gripper_left_link': -1}, {}),
                ({'base_scan~link5': .05, 'base_scan~gripper_left_link': .05}, {}), ({'base_scan~link5': .05, 'base_scan~gripper_left_link': .05}, {})]
        self.assertTrue(any('new_contacts' in p for p in P2.evaluate(self.S, rows, 3)[2]))

    def test_l315_stored_plans_use_only_approved_pairs(self):
        import json
        from pathlib import Path
        p = json.loads((Path(__file__).resolve().parents[2] / 'artifacts/capture_pose_v2/move_plan_v1/move_plan_unfold_B.json').read_text())
        for case in p['orders'][p['chosen_order']]['lidar_cases'].values():
            self.assertLessEqual({k for k in case['start_engaged'] if 'base_scan' in k.split('~')}, P2.LIDAR_EXCEPTION_PAIRS)


if __name__ == '__main__':
    unittest.main()
