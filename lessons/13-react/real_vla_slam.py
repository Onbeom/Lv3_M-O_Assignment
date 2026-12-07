import base64, io, json, math, threading, time
from urllib.request import Request, urlopen
from PIL import Image as PILImage
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Image, LaserScan

MODEL = "gemma4:e4b"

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
        f"You are a Vision-Language-Action (VLA) mobile robot controller doing indoor SLAM.\n"
        f"User Goal: '{goal}'\n"
        f"Lidar distances (meters): front={scan_info['f']:.2f}, left={scan_info['l']:.2f}, right={scan_info['r']:.2f}\n"
        f"Recent actions: {history[-3:]}\n"
        f"Look at the attached front camera image and lidar distances. Decide ONE next safe movement step.\n"
        f"- If User Goal asks to stop/halt, choose 'stop' with value 0.\n"
        f"- If front distance < 0.55m or camera shows an obstacle ahead, turn 'left' or 'right' (30 to 60 degrees) toward the more open side.\n"
        f"- Otherwise, if exploring/moving, move 'forward' (0.3 to 0.6 meters) toward unexplored open space.\n"
        f"Respond in JSON with a short Korean 'reason', 'action', and 'value' (meters for forward/backward, degrees for left/right)."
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
                plan = ask_vla(goal, img, sc, history)
                with lock:
                    if state["goal_id"] != gid or not state["active"]:
                        continue  # 추론 도중 사용자가 새 명령으로 Interrupt한 경우 폐기

                act = plan["action"]
                val = abs(float(plan["value"]))
                reason = plan["reason"]
                history.append(f"{act}({val})")
                print(f"\n[VLA 시각판단] {reason} -> {act} ({val})\n지시 > ", end="", flush=True)
                send_task(act, val)

                if act == "stop":
                    with lock:
                        state["active"] = False
                    continue

                # 동작 수행 시간 동안 대기하되, 새 명령(gid 변경)이 들어오면 즉시 탈출(Interrupt)
                wait_sec = (val / 0.16) if act in ("forward", "backward") else (math.radians(val) / 0.75)
                t0 = time.monotonic()
                while time.monotonic() - t0 < min(wait_sec + 0.4, 4.0):
                    rclpy.spin_once(node, timeout_sec=0.05)
                    with lock:
                        if state["goal_id"] != gid or not state["active"]:
                            break
            except Exception as e:
                print(f"\n[VLA 오류] {e}\n지시 > ", end="", flush=True)
                time.sleep(1.0)

    threading.Thread(target=vla_loop, daemon=True).start()

    print("\n=== 진짜 VLA (카메라+라이다+언어) 자율 주행 & SLAM (종료: q) ===")
    print("로봇이 카메라 화면을 보며 판단·주행하는 도중에도 언제든 새 지시를 입력하면 즉시 전환됩니다!\n")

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
