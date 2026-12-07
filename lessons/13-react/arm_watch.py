#!/usr/bin/env python3
"""팔 감시(구독만, 명령 0). 촬영 launch를 켠 뒤 끝날 때까지 PC에서 계속 돌린다.

/joint_states가 1 s 끊기거나 팔이 처지거나 전류·전압이 이상하면 소리와 큰 글씨로 알린다.
전압은 /dynamic_joint_states에 voltage가 있을 때만 기록한다(없으면 화면에 '전압 없음').
실행: python3 arm_watch.py [--out 폴더]   끝내기: Ctrl+C
"""
import argparse
import json
import math
import struct
import subprocess
import time
import wave
from pathlib import Path

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
LOST_S, SAG_RAD, CUR_MA, CUR_S, LOW_V = 1.0, 0.05, 900.0, 2.0, 11.5


class Watch:
    """판정만(ROS 없음). 시작 자세 = 처음 받은 값."""

    def __init__(self, hold_limit=600.0):
        self.hold_limit, self.t0, self.last, self.start, self.pos, self.over, self.volt = hold_limit, None, None, None, None, None, None

    def update(self, t, pos, cur, volt=None):
        if self.t0 is None:
            self.t0, self.start = t, list(pos)
        self.last, self.pos = t, list(pos)
        if volt is not None:
            self.volt = volt
        hot = any(math.isfinite(c) and abs(c) > CUR_MA for c in cur)
        self.over = (self.over if self.over is not None else t) if hot else None

    def check(self, t):
        if self.last is None:
            return []
        out = []
        if t - self.last > LOST_S:
            out.append(f'모터 값이 {t - self.last:.1f} s째 안 옵니다')
        for n, a, b in zip(ARM, self.pos, self.start):
            if abs(a - b) > SAG_RAD:
                out.append(f'{n}이 시작보다 {math.degrees(a - b):+.1f}° 움직였습니다')
        if self.over is not None and t - self.over >= CUR_S:
            out.append(f'전류가 {CUR_MA:.0f} mA를 {t - self.over:.0f} s째 넘습니다')
        if self.volt is not None and self.volt < LOW_V:
            out.append(f'전압이 낮습니다({self.volt:.2f} V)')
        if not out and t - self.t0 > self.hold_limit:
            out.append(f'팔을 편 지 {(t - self.t0) / 60:.0f}분 — 이제 접으세요')
        return out


def make_beep(path, hz=1000, sec=1.5, rate=16000):
    """경보음(0.15 s 켜고 0.1 s 끔) wav 파일."""
    with wave.open(str(path), 'wb') as f:
        f.setnchannels(1); f.setsampwidth(2); f.setframerate(rate)
        f.writeframes(b''.join(struct.pack('<h', int(24000 * math.sin(2 * math.pi * hz * i / rate)) if (i / rate) % .25 < .15 else 0)
                               for i in range(int(sec * rate))))


def find_voltage(m):
    for name, iv in zip(m.joint_names, m.interface_values):
        for k, v in zip(iv.interface_names, iv.values):
            if 'voltage' in k.lower() and math.isfinite(v):
                return float(v)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=str(Path(__file__).resolve().parents[2] / 'artifacts/arm_watch'))
    ap.add_argument('--hold-limit', type=float, default=600.0, help='팔을 편 채 두는 최대 시간(초)')
    ap.add_argument('--seconds', type=float, default=0.0, help='시험용: 이 시간 뒤 끝냄')
    a = ap.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from control_msgs.msg import DynamicJointState
    rclpy.init()
    node = rclpy.create_node('arm_watch')
    w, S = Watch(a.hold_limit), dict(cur=[float('nan')] * 4, volt=None, n=0)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    wav = out / 'beep.wav'; make_beep(wav)
    f = open(out / time.strftime('watch_%Y%m%d_%H%M%S.jsonl'), 'w')

    def on_js(m):
        d = dict(zip(m.name, m.position)); e = dict(zip(m.name, m.effort)) if m.effort else {}
        if all(n in d for n in ARM):
            S['cur'] = [float(e.get(n, float('nan'))) for n in ARM]; S['n'] += 1
            w.update(time.monotonic(), [d[n] for n in ARM], S['cur'], S['volt'])

    def on_dyn(m):
        S['volt'] = find_voltage(m)

    node.create_subscription(JointState, '/joint_states', on_js, qos_profile_sensor_data)
    node.create_subscription(DynamicJointState, '/dynamic_joint_states', on_dyn, qos_profile_sensor_data)
    print('팔 감시 시작 — 끝날 때까지 켜 두세요. 기록:', f.name, flush=True)
    t_start, t_rec, t_show, t_snd, snd = time.monotonic(), 0.0, 0.0, 0.0, None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            bad = w.check(now)
            if now - t_rec >= 0.2:
                t_rec = now
                f.write(json.dumps(dict(t=round(time.time(), 3), pos=w.pos, ma=S['cur'], volt=S['volt'], n=S['n'], alarm=bad)) + '\n'); f.flush()
            if bad and now - t_snd > 2.0:
                t_snd = now
                print('\a\033[1;41;97m\n' + '!' * 60 + '\n  ' + '\n  '.join(bad) + '\n  팔을 아래에서 손으로 받치세요\n' + '!' * 60 + '\033[0m', flush=True)
                if snd is None or snd.poll() is not None:
                    try:
                        snd = subprocess.Popen(['aplay', '-q', str(wav)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    except OSError:
                        snd = None      # 소리를 못 내면 화면 글씨만
            elif not bad and now - t_show > 5.0:
                t_show = now
                print('아직 /joint_states 없음 — launch 대기' if w.last is None else
                      f'정상 {now - w.t0:4.0f} s  전류 ' + ' '.join(f'{c:.0f}' for c in S['cur']) + ' mA  ' +
                      (f'{S["volt"]:.2f} V' if S['volt'] is not None else '전압 없음'), flush=True)
            if a.seconds and now - t_start > a.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        f.close()


if __name__ == '__main__':
    main()
