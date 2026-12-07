"""PC VLA 연속 주행판 — real_vla_slam.py 기반 (원본은 그대로 둠).

달라진 점
- forward/backward 는 거리 없이 '계속 주행' 명령. Pi(pi_exec_cont.py)가 다음 명령까지 계속 달림.
- 명령을 보내자마자 바로 다음 추론 시작 → 추론하는 동안에도 로봇이 계속 움직임(멈춤 구간 제거).
- left/right 만 회전 각도(value, 도)를 쓰고, 회전이 끝날 때까지만 기다렸다가 다음 추론(과회전 방지).
- 같은 forward 반복 발행 = Pi 쪽 lease 갱신.
- 추론 지연(초)을 출력 → Pi lease_s(기본 8초)보다 길면 lease_s를 늘릴 것.
- 주행 중 새 지시 입력 시 즉시 stop + 새 목표로 전환(Interrupt)은 그대로.
"""
import base64, io, json, math, threading, time
from urllib.request import Request, urlopen
from PIL import Image as PILImage
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Image, LaserScan

MODEL = "gemma4:e4b"
ANG_SPEED = 0.40  # rad/s — Pi pi_exec_cont.py 의 ang_speed 와 같게

SCHEMA = {
    "type": "object",
    "properties": {
        "reason": {"type": "string"},
        "action": {"type": "string", "enum": ["forward", "backward", "left", "right", "stop"]},
        "value": {"type": "number"}
    },
    "required": ["reason", "action", "value"]
}


def ask_vla(goal, img_b64, scan_info, history):
    url = "http://" + "localhost:11434/api/chat"
    prompt = (
        f"You are a Vision-Language-Action (VLA) controller for a mobile robot exploring an indoor room for SLAM.\n"
        f"User Goal: '{goal}'\n"
        f"Lidar distances (meters): front={scan_info['f']:.2f}, left={scan_info['l']:.2f}, right={scan_info['r']:.2f}\n"
        f"Recent actions: {history[-5:]}\n"
        f"The robot keeps executing your last command continuously until your next decision (a few seconds later).\n"
        f"Look at the attached front camera image and lidar distances and decide the next command.\n"
        f"- If User Goal asks to stop/halt, choose 'stop' with value 0.\n"
        f"- 'forward' / 'backward': keep driving continuously (value 0).\n"
        f"- 'left' / 'right': rotate in place by value degrees (15 to 90); afterwards the robot automatically resumes forward.\n"
        f"- If front < 0.60m or the camera shows an obstacle ahead, turn toward the more open side (the larger of left/right).\n"
        f"- Otherwise keep 'forward' toward unexplored open space. Avoid turning back and forth.\n"
        f"Respond in JSON with a short Korean 'reason', 'action', and 'value'."
    )
    msg = {"role": "user", "content": prompt}
    if img_b64:
        msg["images"] = [img_b64]

    body = {
        "model": MODEL,
        "stream": False,
        "think": False,
        "format": SCHEMA,
        "options": {"temperature": 0.2, "num_predict": 128},
        "messages": [msg]
    }
    req = Request(url, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=45) as res:
        return json.loads(json.load(res)["message"]["content"])


def main():
    rclpy.init()
    node = rclpy.create_node("pc_real_vla")
    pub = node.create_publisher(String, "/robot_task", 10)

    state = {
        "img_b64": None,
        "scan": {"f": 9.9, "l": 9.9, "r": 9.9},
        "goal": "",
        "active": False,
        "goal_id": 0,
        "running": True
    }
    lock = threading.Lock()

    def cb_img(msg):
        try:
            if msg.encoding in ("rgb8", "bgr8"):
                im = PILImage.frombytes("RGB", (msg.width, msg.height), bytes(msg.data))
                if msg.encoding == "bgr8":
                    r, g, b = im.split()
                    im = PILImage.merge("RGB", (b, g, r))
                im = im.resize((320, 240))
                buf = io.BytesIO()
                im.save(buf, format="JPEG", quality=70)
                with lock:
                    state["img_b64"] = base64.b64encode(buf.getvalue()).decode("ascii")
        except Exception:
            pass

    def cb_scan(msg):
        n = len(msg.ranges)
        if not n:
            return
        def sm(a, b):
            v = [msg.ranges[int(((d % 360) / 360.0) * n)] for d in range(a, b)]
            v = [r for r in v if msg.range_min < r < msg.range_max and not math.isnan(r)]
            return min(v) if v else 9.9
        with lock:
            state["scan"] = {"f": min(sm(330, 360), sm(0, 30)), "l": sm(30, 100), "r": sm(260, 330)}

    node.create_subscription(Image, "/camera/color/image_raw", cb_img, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", cb_scan, qos_profile_sensor_data)

    def send_task(action, value):
        m = String()
        m.data = json.dumps({"action": action, "value": value})
        pub.publish(m)

    def wait_interruptible(sec, gid):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            with lock:
                if state["goal_id"] != gid or not state["active"]:
                    return

    def vla_loop():
        last_gid = -1
        history = []
        while state["running"] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            with lock:
                active = state["active"]
                goal = state["goal"]
                gid = state["goal_id"]
                img = state["img_b64"]
                sc = state["scan"].copy()

            if not active or not goal:
                time.sleep(0.1)
                continue

            if gid != last_gid:
                history.clear()
                last_gid = gid

            try:
                t0 = time.monotonic()
                plan = ask_vla(goal, img, sc, history)
                lat = time.monotonic() - t0
                with lock:
                    if state["goal_id"] != gid or not state["active"]:
                        continue  # 추론 도중 사용자가 새 명령으로 Interrupt한 경우 폐기

                act = plan["action"]
                val = abs(float(plan["value"]))
                if act in ("left", "right"):
                    val = min(max(val, 15.0), 90.0)
                elif act in ("forward", "backward"):
                    val = 0.0
                reason = plan["reason"]
                history.append(f"{act}({val:.0f})" if act in ("left", "right") else act)
                print(f"\n[VLA 시각판단 {lat:.1f}s] {reason} -> {act}"
                      + (f" ({val:.0f}°)" if act in ("left", "right") else "")
                      + "\n지시 > ", end="", flush=True)
                send_task(act, val)

                if act == "stop":
                    with lock:
                        state["active"] = False
                    continue

                if act in ("left", "right"):
                    # 회전 도중 화면으로 다시 판단하면 과회전하므로 회전 끝까지만 대기 (Pi는 이후 자동 전진)
                    wait_interruptible(math.radians(val) / ANG_SPEED + 0.3, gid)
                # forward/backward: 대기 없이 바로 다음 추론 → 그동안 로봇은 계속 주행
            except Exception as e:
                print(f"\n[VLA 오류] {e}\n지시 > ", end="", flush=True)
                time.sleep(1.0)

    threading.Thread(target=vla_loop, daemon=True).start()

    print("\n=== VLA 연속 주행 & SLAM (종료: q) ===")
    print("거리 없이 방향만 판단합니다. 주행 중 언제든 새 지시를 입력하면 즉시 전환됩니다.\n")

    try:
        while True:
            text = input("지시 > ").strip()
            if text.lower() in ("q", "exit", "종료"):
                break
            if not text:
                continue
            # 즉시 현재 로봇 정지(Interrupt) 후 새 지시로 전환
            send_task("stop", 0)
            with lock:
                state["goal_id"] += 1
                state["goal"] = text
                state["active"] = True
            print(f"[새 지시 즉시 반영] '{text}'")
    finally:
        send_task("stop", 0)
        state["running"] = False
        time.sleep(0.2)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
