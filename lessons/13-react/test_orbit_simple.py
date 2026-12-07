"""orbit_simple_ctl 시험: 단순 차동 구동 모형으로 한 바퀴 도는지, 오차·잡음에 버티는지."""
import math
import random
import unittest

from orbit_simple_ctl import (LapTracker, align_cmd, orbit_cmd, pi_front, pi_speed_factor, pose_mat,
                              predict_after_align, project, push_to_center, ring_ahead, ring_hits, target_polar, wrap,
                              ring_band, cells_of, persistent_cells, repeated)

# 촬영 자세 B [1.333,-.27303,1.10982,-.80752]에서 r6.urdf로 계산한 base_footprint→camera_color_optical_frame
T_BC = [[0.9719, -0.1237, 0.2005, -0.083], [-0.2356, -0.5104, 0.8271, 0.1257], [0.0, -0.851, -0.5251, 0.2774], [0, 0, 0, 1]]
K = [605.85, 0, 324.37, 0, 605.68, 245.14, 0, 0, 1]


def step(pose, vx, wz, dt, slip=0.0, rng=None):
    x, y, yaw = pose
    if rng is not None and slip:
        vx *= 1 + rng.gauss(0, slip)
        wz *= 1 + rng.gauss(0, slip)
    return (x + vx * dt * math.cos(yaw), y + vx * dt * math.sin(yaw), wrap(yaw + wz * dt))


def run(pose, target, phi0, v0=0.04, dt=0.1, slip=0.0, seed=0, laps=1.0, t_max=400.0):
    rng = random.Random(seed)
    d0, _ = target_polar(pose, target)
    r0 = d0
    # 1) 방위 맞추기(제자리)
    t = 0.0
    while True:
        _, phi = target_polar(pose, target)
        wz, done = align_cmd(phi, phi0)
        if done:
            break
        pose = step(pose, 0.0, wz, dt, slip, rng)
        t += dt
        assert t < 60, 'align timeout'
    lap = LapTracker(pose, target)
    errs_r, errs_phi = [], []
    while abs(lap.total) < laps * 2 * math.pi:
        d, phi = target_polar(pose, target)
        errs_r.append(abs(d - r0))
        errs_phi.append(abs(wrap(phi - phi0)))
        vx, wz = orbit_cmd(d, phi, r0, phi0, v0)
        pose = step(pose, vx, wz, dt, slip, rng)
        lap.update(pose, target)
        t += dt
        if t > t_max:
            break
    return dict(t=t, lap=lap.total, max_r=max(errs_r), max_phi=math.degrees(max(errs_phi)), r0=r0)


class OrbitSimpleTest(unittest.TestCase):
    def test_left_target_full_lap(self):
        r = run((0, 0, 0), (0.0, 0.5), math.radians(90))
        self.assertGreaterEqual(r['lap'], 2 * math.pi)
        self.assertLess(r['max_r'], 0.01)
        self.assertLess(r['t'], 90)          # 0.04 m/s, r 0.5 → 약 79 s

    def test_off_bearing_start_aligns_then_laps(self):
        # 대상이 왼쪽 앞 60°에 있음 → 제자리로 90°에 맞춘 뒤 돈다
        r = run((0, 0, 0), (0.5 * math.cos(math.radians(60)), 0.5 * math.sin(math.radians(60))), math.radians(90))
        self.assertGreaterEqual(r['lap'], 2 * math.pi)
        self.assertLess(r['max_r'], 0.01)

    def test_start_far_and_near(self):
        # 사용자가 놓은 거리 그대로(r0 = 시작 거리) 유지 — 0.35 m, 0.8 m
        for dist in (0.35, 0.8):
            r = run((0, 0, 0), (0.0, dist), math.radians(90), t_max=900)
            self.assertGreaterEqual(r['lap'], 2 * math.pi, dist)
            self.assertLess(r['max_r'], 0.01, dist)

    def test_right_side_target_clockwise(self):
        r = run((0, 0, 0), (0.0, -0.5), math.radians(-90))
        self.assertLessEqual(r['lap'], -2 * math.pi)
        self.assertLess(r['max_r'], 0.01)

    def test_wheel_slip_noise(self):
        for seed in range(5):
            r = run((0, 0, 0), (0.0, 0.5), math.radians(90), slip=0.15, seed=seed)
            self.assertGreaterEqual(r['lap'], 2 * math.pi)
            self.assertLess(r['max_r'], 0.04, seed)
            self.assertLess(r['max_phi'], 10, seed)

    def test_speed_limits(self):
        for d in (0.2, 0.5, 1.0):
            for phi in (-3, -1, 0, 1, 3):
                vx, wz = orbit_cmd(d, phi, 0.5, math.radians(90), 0.04)
                self.assertLessEqual(abs(wz), 0.20 + 1e-9)
                self.assertEqual(vx, 0.04)


    def test_pi_front_rule(self):
        # 0.22 m 이하(자기 몸) 무시, ±20° 밖 무시, 3번째 최소
        n = 360
        inc = 2 * math.pi / n
        r = [float('inf')] * n
        r[0], r[1], r[359] = 0.5, 0.6, 0.55      # 정면 3점
        r[2] = 0.2                               # 자기 몸
        r[90] = 0.25                             # 옆(대상)
        self.assertAlmostEqual(pi_front(r, 0.0, inc), 0.6)
        r[1] = float('nan')
        self.assertEqual(pi_front(r, 0.0, inc), float('inf'))
        self.assertEqual(pi_speed_factor(0.29), 0.0)
        self.assertAlmostEqual(pi_speed_factor(0.5), 0.5)
        self.assertEqual(pi_speed_factor(0.32), 0.3)
        self.assertEqual(pi_speed_factor(2.0), 1.0)

    def test_pi_slowdown_keeps_circle(self):
        # Pi가 vx만 f배로 줄이는 상황: wz도 v·f 기준으로 계산하면 원이 유지된다
        target, phi0, v = (0.0, 0.5), math.radians(90), 0.04
        res = {}
        for scale_wz in (True, False):
            pose = (0.0, 0.0, 0.0)
            worst = 0.0
            for k in range(1200):
                f = 0.3 if (k // 100) % 2 else 1.0
                d, phi = target_polar(pose, target)
                worst = max(worst, abs(d - 0.5))
                _, wz = orbit_cmd(d, phi, 0.5, phi0, v * f if scale_wz else v)
                pose = step(pose, v * f, wz, 0.1)
            res[scale_wz] = worst
        self.assertLess(res[True], 0.005)
        self.assertGreater(res[False], 2 * res[True])   # 보정 안 하면 더 흔들림(비교용)

    def test_predict_after_align_pose_b(self):
        # 대상이 차체 왼쪽 0.45~0.55 m, 높이 6 cm면 640x480 안(여백 40 px)
        for d in (0.45, 0.5, 0.55):
            for yaw in (0.0, 1.0, -2.0):
                Tb = pose_mat(1.0, -2.0, yaw)
                import numpy as np
                Tc = (np.asarray(Tb) @ np.asarray(T_BC)).tolist()
                u, v = predict_after_align(Tc, Tb, K, d, math.radians(90), 0.06)
                self.assertTrue(40 <= u <= 600 and 40 <= v <= 440, (d, yaw, u, v))
                # 같은 점을 직접 투영해도 같아야 함
                p = (1.0 + d * math.cos(yaw + math.pi / 2), -2.0 + d * math.sin(yaw + math.pi / 2), 0.06)
                u2, v2 = project(Tc, K, p)
                self.assertAlmostEqual(u, u2, 6)
                self.assertAlmostEqual(v, v2, 6)
        # 오른쪽은 카메라 뒤/밖
        Tb = pose_mat(0, 0, 0)
        import numpy as np
        Tc = (np.asarray(Tb) @ np.asarray(T_BC)).tolist()
        self.assertIsNone(predict_after_align(Tc, Tb, K, 0.5, math.radians(-90), 0.06))

    def test_push_to_center(self):
        x, y = push_to_center((0.0, 0.5), (0.0, 0.1), 0.026)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.526)
        self.assertEqual(push_to_center((1, 2), (1, 2), 0.03), (1, 2))


    def test_ring_band_covers_rear_corner(self):
        for r in (0.35, 0.5, 0.8):
            lo, hi = ring_band(r)
            self.assertAlmostEqual(lo, r - 0.21)
            # 바깥 뒤 모서리(대상 기준 hypot(.205, r+.16))보다 .05 바깥
            self.assertAlmostEqual(hi - math.hypot(0.205, r + 0.16), 0.05)
            self.assertGreater(hi - r, 0.20)   # 옛 ±.20 띠보다 바깥

    def test_ring_obstacles(self):
        tgt, r0 = (0.0, 0.0), 0.5
        lo, hi = ring_band(r0)
        pts = [(0.03, 0.0),               # 대상 자체 → 제외
               (0.0, 0.62),               # 띠 안(90°)
               (0.0, -0.95),              # 띠 밖
               (0.0, 0.74),               # 뒤 모서리 쪽(옛 ±.20 띠에선 빠지던 곳)
               (0.62 * math.cos(math.radians(30)), 0.62 * math.sin(math.radians(30)))]   # 띠 안(30°)
        h = ring_hits(pts, tgt, lo, hi)
        self.assertEqual(len(h), 3)
        ah = ring_ahead(h, 0.0, +1)
        self.assertEqual(len(ah), 1)
        self.assertAlmostEqual(math.degrees(ah[0][0]), 30, 3)
        self.assertEqual(len(ring_ahead(h, 0.0, -1)), 0)
        self.assertEqual(len(ring_ahead(h, math.radians(350), +1)), 1)

    def test_thin_pole_persistence(self):
        pole = [(0.62, 0.0)]                       # 점 1개(가는 봉)
        noise = [[(0.3, 0.4)], [], [(-0.2, 0.5)], [], []]
        scans = [cells_of(pole + n) for n in noise]
        self.assertEqual(persistent_cells(scans, 3), cells_of(pole))   # 봉은 5장 중 5장 → 거부
        self.assertEqual(persistent_cells([cells_of(n) for n in noise], 3), set())   # 단발 잡음만이면 통과
        # 원주 중: 연속 2장
        self.assertTrue(repeated(cells_of([(0.62, 0.0)]), cells_of([(0.63, 0.01)])))
        self.assertFalse(repeated(cells_of([(0.3, 0.4)]), cells_of([(0.62, 0.0)])))
        self.assertFalse(repeated(set(), cells_of(pole)))

if __name__ == '__main__':
    unittest.main()
