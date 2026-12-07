import json, math, time
from urllib.request import Request, urlopen
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState, LaserScan

MODEL = "qwen2.5:1.5b"
SYSTEM = """Translate Korean robot movement commands into JSON.
action:
- 'explore': 자율 탐사/SLAM/계속 돌아다녀/안 가본 곳 위주로 탐색/부딪히지 말고 돌아
- 'forward': 전진/앞으로
- 'backward': 후진/뒤로
- 'left': 좌회전/왼쪽
- 'right': 우회전/오른쪽
- 'stop': 정지/멈춰
value: distance in meters (e.g. 50cm->0.5, 1m->1.0) for forward/backward, angle in degrees (e.g. 90도->90) for left/right, or 0 for explore/stop."""

SCHEMA = {
    "type": "object",
    "properties": {
        "action": {"type": "string", "enum": ["explore", "forward", "backward", "left", "right", "stop"]},
        "value": {"type": "number"}
    },
    "required": ["action", "value"]
}

def ask_llm(text):
    host = "http://" + "localhost:11434/api/chat"
    payload = {
        "model": MODEL, "stream": False, "format": SCHEMA,
        "options": {"temperature": 0, "num_predict": 64},
        "messages": [{"role": "system", "content": SYSTEM}, {"role": "user", "content": text}]
    }
    req = Request(host, data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=30) as res:
        return json.loads(json.load(res)["message"]["content"])

def main():
    rclpy.init()
    node = rclpy.create_node("chat_slam_driver")
    pub = node.create_publisher(TwistStamped, "/cmd_vel", 10)
    names = ["wheel_left_joint", "wheel_right_joint"]
    pos = []
    scan_data = {"front": 9.9, "left": 9.9, "right": 9.9}

    def cb_joint(msg):
        if all(n in msg.name for n in names):
            pos[:] = [msg.position[msg.name.index(n)] for n in names]

    def cb_scan(msg):
        n = len(msg.ranges)
        if n == 0:
            return
        def sector_min(deg_start, deg_end):
            vals = []
            for d in range(deg_start, deg_end):
                idx = int(((d % 360) / 360.0) * n)
                r = msg.ranges[idx]
                if msg.range_min < r < msg.range_max and not math.isnan(r):
                    vals.append(r)
            return min(vals) if vals else 9.9

        scan_data["front"] = min(sector_min(330, 360), sector_min(0, 30))
        scan_data["left"] = sector_min(30, 100)
        scan_data["right"] = sector_min(260, 330)

    node.create_subscription(JointState, "/joint_states", cb_joint, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", cb_scan, qos_profile_sensor_data)

    def send(vx, wz):
        m = TwistStamped()
        # no stamp
        m.header.frame_id = "base_link"
        m.twist.linear.x = float(vx)
        m.twist.angular.z = float(wz)
        pub.publish(m)

    # 최대 2초만 센서 대기 후 즉시 프롬프트 오픈
    t0 = time.monotonic()
    while not pos and time.monotonic() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"[연결 상태] 바퀴 엔코더: {'OK' if pos else '대기중'}, 구독자 수: {pub.get_subscription_count()}")

    print("\n=== 한국어 자연어 & 자율 SLAM 조종기 (종료: q) ===")
    print("예시 1: '현재 공간을 slam할거야. 부딪히지 말고 계속 돌아'")
    print("예시 2: '앞으로 1미터 전진', '왼쪽으로 90도 회전'\n")

    try:
        while True:
            cmd_text = input("명령 입력 > ").strip()
            if cmd_text.lower() in ("q", "exit", "종료"):
                break
            if not cmd_text:
                continue

            plan = ask_llm(cmd_text)
            act, val = plan["action"], abs(float(plan["value"]))
            print(f"해석 결과: {plan}")

            if act == "explore":
                print("자율 SLAM 탐색 시작! (중단하려면 Ctrl+C 를 누르세요)")
                turn_dir = 1.0
                try:
                    while True:
                        rclpy.spin_once(node, timeout_sec=0.025)
                        f, l, r = scan_data["front"], scan_data["left"], scan_data["right"]
                        if f < 0.45:
                            turn_dir = 1.0 if l >= r else -1.0
                            send(0.0, 0.75 * turn_dir)
                        else:
                            bias = max(-0.25, min(0.25, (l - r) * 0.25))
                            send(0.18, bias)
                except KeyboardInterrupt:
                    print("\n자율 탐색 일시 정지!")
                finally:
                    for _ in range(5):
                        send(0.0, 0.0)
                        rclpy.spin_once(node, timeout_sec=0.03)
                continue

            if act == "stop" or val == 0:
                send(0.0, 0.0)
                continue

            start = pos.copy()
            target_wheel_m = val if act in ("forward", "backward") else (math.radians(val) * 0.287 / 2.0)
            vx = 0.12 if act == "forward" else (-0.12 if act == "backward" else 0.0)
            wz = 0.6 if act == "left" else (-0.6 if act == "right" else 0.0)
            est_sec = target_wheel_m / (abs(vx) if vx else abs(wz) * 0.287 / 2.0)

            t_start = time.monotonic()
            t_end = t_start + max(30.0, est_sec + 5.0)
            while time.monotonic() < t_end:
                rclpy.spin_once(node, timeout_sec=0.025)
                if act == "forward" and scan_data["front"] < 0.30:
                    print("전방 장애물 감지로 안전 정지!")
                    break
                if start and pos:
                    moved = sum(abs(p - q) * 0.033 for p, q in zip(pos, start)) / 2.0
                    if moved >= target_wheel_m:
                        break
                elif time.monotonic() - t_start >= est_sec:
                    break
                send(vx, wz)

            for _ in range(5):
                send(0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.03)
            print("이동 완료!\n")
    finally:
        send(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
