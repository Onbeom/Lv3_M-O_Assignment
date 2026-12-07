import json, math, threading, time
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
- 'stop': 정지/멈춰/그만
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
    node = rclpy.create_node("pc_interrupt_vla")
    pub = node.create_publisher(TwistStamped, "/cmd_vel", 10)
    names = ["wheel_left_joint", "wheel_right_joint"]

    state = {
        "pos": [],
        "pi_stamp": None,
        "front": 9.9, "left": 9.9, "right": 9.9,
        "action": "stop", "value": 0.0,
        "start_pos": [], "start_time": 0.0,
        "running": True
    }
    lock = threading.Lock()

    def cb_joint(msg):
        with lock:
            state["pi_stamp"] = msg.header.stamp
            if all(n in msg.name for n in names):
                state["pos"] = [msg.position[msg.name.index(n)] for n in names]

    def cb_scan(msg):
        n = len(msg.ranges)
        if n == 0:
            return
        def smin(d1, d2):
            vals = [msg.ranges[int(((d % 360) / 360.0) * n)] for d in range(d1, d2)]
            vals = [r for r in vals if msg.range_min < r < msg.range_max and not math.isnan(r)]
            return min(vals) if vals else 9.9
        with lock:
            state["front"] = min(smin(330, 360), smin(0, 30))
            state["left"] = smin(30, 100)
            state["right"] = smin(260, 330)

    node.create_subscription(JointState, "/joint_states", cb_joint, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", cb_scan, qos_profile_sensor_data)

    def send(vx, wz):
        m = TwistStamped()
        with lock:
            m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.twist.linear.x = float(vx)
        m.twist.angular.z = float(wz)
        pub.publish(m)

    # 백그라운드 제어 루프 (로봇 구동 + Interrupt 감시)
    def control_loop():
        while state["running"] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            with lock:
                act, val = state["action"], state["value"]
                f, l, r = state["front"], state["left"], state["right"]
                pos, spos, stime = state["pos"].copy(), state["start_pos"].copy(), state["start_time"]

            if act == "stop":
                send(0.0, 0.0)
            elif act == "explore":
                if f < 0.45:
                    send(0.0, 0.75 * (1.0 if l >= r else -1.0))
                else:
                    bias = max(-0.25, min(0.25, (l - r) * 0.25))
                    send(0.18, bias)
            elif act in ("forward", "backward", "left", "right"):
                if act == "forward" and f < 0.30:
                    print("\n[안전 정지] 전방 장애물 감지!\n명령 > ", end="", flush=True)
                    with lock:
                        state["action"] = "stop"
                    send(0.0, 0.0)
                    continue

                target_m = val if act in ("forward", "backward") else (math.radians(val) * 0.287 / 2.0)
                vx = 0.16 if act == "forward" else (-0.16 if act == "backward" else 0.0)
                wz = 0.75 if act == "left" else (-0.75 if act == "right" else 0.0)

                if spos and pos:
                    moved = sum(abs(p - q) * 0.033 for p, q in zip(pos, spos)) / 2.0
                else:
                    speed = abs(vx) if vx else (abs(wz) * 0.287 / 2.0)
                    moved = (time.monotonic() - stime) * speed

                if moved >= target_m:
                    print(f"\n[완료] {act} ({val})\n명령 > ", end="", flush=True)
                    with lock:
                        state["action"] = "stop"
                    send(0.0, 0.0)
                else:
                    send(vx, wz)

    t = threading.Thread(target=control_loop, daemon=True)
    t.start()

    print("\n=== PC 단독 Interrupt 가능 한국어 VLA 조종기 (종료: q) ===")
    print("로봇이 움직이는 중에도 언제든 새 명령을 입력하면 즉시 하던 작업을 멈추고 전환됩니다!\n")

    try:
        while True:
            text = input("명령 > ").strip()
            if text.lower() in ("q", "exit", "종료"):
                break
            if not text:
                continue
            plan = ask_llm(text)
            with lock:
                state["action"] = plan["action"]
                state["value"] = abs(float(plan["value"]))
                state["start_pos"] = state["pos"].copy()
                state["start_time"] = time.monotonic()
            print(f"[즉시 실행/전환] {plan}")
    finally:
        state["running"] = False
        t.join(timeout=1.0)
        for _ in range(5):
            send(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
