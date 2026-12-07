#!/usr/bin/env python3
"""팔 자세 유지 감시(PC 또는 Pi): /joint_states를 N초 동안 보며 관절이 처지거나 메시지가 끊기는지 기록.

  python3 arm_hold_watch.py            # 300 s(5분), 30 s마다 경과 출력
  python3 arm_hold_watch.py --sec 120

끝에: 메시지 수·평균 Hz·최대 간격, 관절별 처음→끝 값과 최대 변화(rad).
판정: 관절 최대 변화 > --drop-rad(0.05) 이거나 1 s 넘게 끊기면 '문제'.
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

J = ('joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sec', type=float, default=300.0)
    ap.add_argument('--drop-rad', type=float, default=0.05)
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node('arm_hold_watch')
    rows, gaps, last = [], [], [None]

    def cb(m):
        now = time.monotonic()
        if last[0] is not None:
            gaps.append(now - last[0])
        last[0] = now
        d = dict(zip(m.name, m.position))
        if all(k in d for k in J):
            rows.append([d[k] for k in J])

    n.create_subscription(JointState, '/joint_states', cb, qos_profile_sensor_data)
    t0, shown = time.monotonic(), 0
    try:
        while time.monotonic() - t0 < a.sec:
            rclpy.spin_once(n, timeout_sec=0.2)
            el = time.monotonic() - t0
            if el >= shown + 30:
                shown += 30
                cur = np.round(rows[-1], 3).tolist() if rows else None
                print(f'{shown:4d} s  메시지 {len(rows)}  지금 {cur}', flush=True)
    except KeyboardInterrupt:
        pass
    el = time.monotonic() - t0
    if not rows:
        print('/joint_states 못 받음 — Pi bringup·ROS_DOMAIN_ID 확인')
        return
    x = np.array(rows)
    g = max(gaps) if gaps else 0.0
    span = x.max(0) - x.min(0)
    print(f'{el:.0f} s 감시: 메시지 {len(rows)}개, 평균 {len(rows) / el:.1f} Hz, 최대 간격 {g:.2f} s')
    print('관절', list(J))
    print('처음', np.round(x[0], 3).tolist())
    print('끝  ', np.round(x[-1], 3).tolist())
    print('최대 변화(rad)', np.round(span, 4).tolist())
    bad = [J[i] for i in range(4) if span[i] > a.drop_rad]
    if bad or g > 1.0:
        print(f'문제: {"처짐 " + str(bad) if bad else ""} {"끊김 %.1f s" % g if g > 1.0 else ""}')
    else:
        print('정상: 처짐·끊김 없음')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
