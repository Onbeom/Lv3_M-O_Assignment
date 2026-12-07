"""PC 병렬 VLA — 바퀴(SLAM·자유 이동)와 팔(RealSense+매니퓰레이터)을 각각 독립 루프로 동시에 판단.

Pi에서 함께 실행: pi_exec_cont.py(바퀴, /robot_task) + pi_arm_exec.py(팔, /arm_task)

입력 규칙 (지시 > )
  주행 지시 : 그냥 입력 또는 '주행 ...'      예) 천천히 방을 탐험하며 SLAM 지도 만들어
  팔 지시   : '팔 ...' 또는 'arm ...'          예) 팔 빨간 블록 집어
  정지      : '정지'(둘 다) / '주행 정지' / '팔 정지'
  각 루프는 자기 지시만 Interrupt 됨 → 팔 지시를 내려도 바퀴는 계속 주행(반대도 동일).
주의: 두 루프가 같은 Ollama 모델을 동시에 부르므로, Ollama가 직렬 처리하면 각 지연이 늘어남.
      (서버 실행 전 OLLAMA_NUM_PARALLEL=2 로 병렬 처리 가능, GPU 메모리 여유 필요)
"""
import base64, io, json, math, threading, time
from urllib.request import Request, urlopen
from PIL import Image as PILImage
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry

MODEL = "gemma4:e4b"
ANG_SPEED = 0.40  # rad/s — Pi pi_exec_cont.py 의 ang_speed 와 같게

DRIVE_SCHEMA = {
    "type": "object",
    "properties": {
        "reason": {"type": "string"},
        "action": {"type": "string", "enum": ["turn_by", "move_by", "forward", "backward", "left", "right", "stop"]},
        "value": {"type": "number"}
    },
    "required": ["reason", "action", "value"]
}
ARM_ACTIONS = ["pick", "place", "home", "ready", "reach", "open", "close", "left", "right",
               "forward", "back", "up", "down", "done"]
SKILLS = ("pick", "place")   # Pi pi_pick_ik.py(깊이+TF+IK)가 실행하는 고수준 기술
ARM_SCHEMA = {
    "type": "object",
    "properties": {
        "reason": {"type": "string"},
        "action": {"type": "string", "enum": ARM_ACTIONS},
        "color": {"type": "string", "enum": ["red", "blue", "green", "yellow", "none"]},
        "value": {"type": "number"}
    },
    "required": ["reason", "action", "color", "value"]
}


def ollama(prompt, img_b64, schema):
    msg = {"role": "user", "content": prompt}
    if img_b64:
        msg["images"] = [img_b64]
    body = {"model": MODEL, "stream": False, "think": False, "format": schema,
            "options": {"temperature": 0.2, "num_predict": 256}, "messages": [msg]}
    req = Request("http://" + "localhost:11434/api/chat", data=json.dumps(body).encode(),
                  headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=60) as res:
        return json.loads(json.load(res)["message"]["content"])


def drive_prompt(goal, sc, history):
    return (
        f"You are a Vision-Language-Action (VLA) controller for a mobile robot exploring an indoor room for SLAM.\n"
        f"User Goal: '{goal}'\n"
        f"Lidar distances (meters): front={sc['f']:.2f}, left={sc['l']:.2f}, right={sc['r']:.2f}\n"
        f"Recent actions: {history[-5:]}\n"
        f"The robot keeps executing your last command continuously until your next decision (a few seconds later).\n"
        f"Look at the attached front camera image and lidar distances and decide the next command.\n"
        f"- If User Goal asks to stop/halt, choose 'stop' with value 0.\n"
        f"- If User Goal gives an exact amount (e.g. '30도 돌아', '20cm 뒤로', '10도 우회전'), use ONE bounded action: "
        f"'turn_by' with value = signed degrees (+left, -right) or 'move_by' with value = signed meters (+forward, -backward). "
        f"It is executed exactly once and then the goal is finished.\n"
        f"- The continuous actions below are only for open-ended goals such as exploring or SLAM.\n"
        f"- 'forward' / 'backward': keep driving continuously (value 0).\n"
        f"- 'left' / 'right': rotate in place by value degrees (15 to 90); afterwards the robot automatically resumes forward.\n"
        f"- If front < 0.60m or the camera shows an obstacle ahead, turn toward the more open side (the larger of left/right).\n"
        f"- Otherwise keep 'forward' toward unexplored open space. Avoid turning back and forth.\n"
        f"Respond in JSON with a short Korean 'reason', 'action', and 'value'."
    )


def arm_prompt(goal, arm, history, skill):
    return (
        f"You control a 4-DOF arm with a gripper (OpenMANIPULATOR-X) mounted on the front of a mobile robot.\n"
        f"The attached image is from the robot's front RealSense camera.\n"
        f"User Goal: '{goal}'\n"
        f"Arm status: pose={arm.get('pose')}, joints(rad)={arm.get('joints')}, gripper={arm.get('gripper')} "
        f"(about 0.01=open, -0.01=closed)\n"
        f"Last skill result: {skill or 'none'}\n"
        f"Recent arm actions: {history[-6:]}\n"
        f"Choose ONE next arm action:\n"
        f"- pick (color=red/blue/green/yellow): RELIABLE skill. The robot measures the colored object with the depth "
        f"camera, turns and drives to it, and grasps it with inverse kinematics. Use this whenever the goal is to grab, "
        f"pick up or hold a colored object that is visible.\n"
        f"- place: RELIABLE skill. Put the held object down in front of the robot and fold the arm.\n"
        f"- After 'pick' reports picked, do the rest of the goal (e.g. place) or choose done. If it reports missed or "
        f"error, you may try pick once more, otherwise choose done.\n"
        f"Low-level actions (only for small manual adjustments, color=none):\n"
        f"- home: fold the arm (safe for driving). ready: raise the arm in front, gripper angled down.\n"
        f"- reach: lower the arm toward the floor in front of the robot.\n"
        f"- open / close: gripper.\n"
        f"- left / right: rotate the arm base by value degrees (5 to 30) to center the target horizontally.\n"
        f"- forward / back: extend / retract by value degrees (5 to 20). up / down: raise / lower by value degrees (5 to 20).\n"
        f"- done: the goal is complete (value 0).\n"
        f"Never repeat the same pose action twice in a row, and do not alternate between ready and reach. "
        f"If the target is not visible or not reachable, choose 'done'.\n"
        f"Respond in JSON with a short Korean 'reason', 'action', and 'value'."
    )


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 때 정지 명령 확실히 발행
    node = rclpy.create_node("pc_vla_parallel")
    drive_pub = node.create_publisher(String, "/robot_task", 10)
    arm_pub = node.create_publisher(String, "/arm_task", 10)
    ros_lock = threading.Lock()  # rclpy 노드는 한 스레드만 spin

    lock = threading.Lock()
    state = {"img_b64": None, "scan": {"f": 9.9, "l": 9.9, "r": 9.9}, "arm": {}, "running": True}
    slots = {"drive": {"goal": "", "active": False, "gid": 0},
             "arm": {"goal": "", "active": False, "gid": 0}}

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

    def cb_arm(msg):
        try:
            with lock:
                state["arm"] = json.loads(msg.data)
        except Exception:
            pass

    # 원본 구독은 Wi-Fi를 막으므로 Pi pi_cam_relay.py의 JPEG(320×240, 5 Hz)를 그대로 사용
    from sensor_msgs.msg import CompressedImage
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    def cb_jpg(msg):
        with lock:
            state["img_b64"] = base64.b64encode(bytes(msg.data)).decode("ascii")

    node.create_subscription(CompressedImage, "/camera/color/jpeg", cb_jpg,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(LaserScan, "/scan", cb_scan, qos_profile_sensor_data)

    def cb_odom(msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        with lock:
            state["odom"] = (p.x, p.y, math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))

    node.create_subscription(Odometry, "/odom", cb_odom, 10)
    node.create_subscription(String, "/arm_status", cb_arm, 10)
    pick_pub = node.create_publisher(String, "/pick_task", 10)

    def cb_pick(msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        with lock:
            state["pick_seq"] = state.get("pick_seq", 0) + 1
            state["pick"] = d
        if d.get("state") in ("detected", "refined", "turn", "drive", "picked", "missed", "placed", "error"):
            print("\n[기술] " + ", ".join(f"{k}={v}" for k, v in d.items()
                                         if k in ("state", "link1", "deg", "dist", "step", "message", "gripper"))
                  + "\n지시 > ", end="", flush=True)

    node.create_subscription(String, "/pick_status", cb_pick, 10)

    def spin_thread():
        while state["running"] and rclpy.ok():
            with ros_lock:
                rclpy.spin_once(node, timeout_sec=0.05)
    threading.Thread(target=spin_thread, daemon=True).start()

    def send(pub, action, value=0):
        pub.publish(String(data=json.dumps({"action": action, "value": value})))

    def say(tag, text):
        print(f"\n[{tag}] {text}\n지시 > ", end="", flush=True)

    def interrupted(name, gid):
        with lock:
            s = slots[name]
            return s["gid"] != gid or not s["active"]

    def wait(sec, name, gid):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            if interrupted(name, gid):
                return
            time.sleep(0.05)

    def bounded_move(act, value, gid):
        """정해진 각도(°)/거리(m)를 /odom으로 재며 한 번 실행하고 정지."""
        with lock:
            start = state.get("odom")
        if act == "turn_by":
            deg = max(min(value, 180.0), -180.0)
            pub_json = {"action": "left" if deg > 0 else "right", "value": abs(deg), "then": "stop"}
            drive_pub.publish(String(data=json.dumps(pub_json)))
            limit = math.radians(abs(deg)) / ANG_SPEED + 2.0
        else:
            dist = max(min(value, 1.0), -1.0)
            send(drive_pub, "forward" if dist > 0 else "backward")
            limit = abs(dist) / 0.10 * 1.6 + 2.0
        t0, done = time.monotonic(), "timeout"
        try:
            while time.monotonic() - t0 < limit:
                if interrupted("drive", gid):
                    return "interrupted"
                time.sleep(0.05)
                with lock:
                    now = state.get("odom")
                if not (start and now):
                    continue
                if act == "turn_by":
                    turned = math.degrees(math.atan2(math.sin(now[2] - start[2]), math.cos(now[2] - start[2])))
                    if abs(turned) >= abs(deg) - 2:
                        done = f"{turned:+.1f}°"; break
                else:
                    moved = math.hypot(now[0] - start[0], now[1] - start[1])
                    if moved >= abs(dist) - 0.01:
                        done = f"{moved:.3f} m"; break
                    if int((time.monotonic() - t0) * 20) % 40 == 0:   # lease 갱신
                        send(drive_pub, "forward" if dist > 0 else "backward")
            return done
        finally:
            send(drive_pub, "stop")

    # ---------- 바퀴 루프 (연속 주행) ----------
    def drive_loop():
        last_gid, history = -1, []
        while state["running"]:
            with lock:
                s = dict(slots["drive"]); img = state["img_b64"]; sc = dict(state["scan"])
            if not s["active"] or not s["goal"]:
                time.sleep(0.1); continue
            if s["gid"] != last_gid:
                history.clear(); last_gid = s["gid"]
            try:
                t0 = time.monotonic()
                plan = ollama(drive_prompt(s["goal"], sc, history), img, DRIVE_SCHEMA)
                lat = time.monotonic() - t0
                if interrupted("drive", s["gid"]):
                    continue
                act, raw = plan["action"], float(plan["value"])
                with lock:
                    skill_busy = state.get("skill_busy", False)
                if skill_busy:   # 팔 기술(pick)이 바퀴를 쓰는 중 → 주행 명령 보류
                    time.sleep(0.5); continue
                if act in ("turn_by", "move_by"):
                    say(f"주행 {lat:.1f}s", f"{plan['reason']} -> {act} ({raw:+.2f}{'°' if act == 'turn_by' else ' m'})")
                    result = bounded_move(act, raw, s["gid"])
                    say("주행", f"{act} 완료: {result} — 지시 종료")
                    with lock:
                        if slots["drive"]["gid"] == s["gid"]:
                            slots["drive"]["active"] = False   # 정해진 양 명령은 한 번 실행 후 끝
                    continue
                val = abs(raw)
                val = min(max(val, 15.0), 90.0) if act in ("left", "right") else 0.0
                history.append(f"{act}({val:.0f})" if act in ("left", "right") else act)
                say(f"주행 {lat:.1f}s", f"{plan['reason']} -> {act}" + (f" ({val:.0f}°)" if val else ""))
                send(drive_pub, act, val)
                if act == "stop":
                    with lock:
                        slots["drive"]["active"] = False
                elif act in ("left", "right"):
                    wait(math.radians(val) / ANG_SPEED + 0.3, "drive", s["gid"])
            except Exception as e:
                say("주행 오류", e); time.sleep(1.0)

    # ---------- 팔 루프 ----------
    POSE_ACTS = ("home", "ready", "reach", "open", "close")
    MAX_ARM_STEPS = 20

    def arm_give_up(why):
        say("팔", f"{why} → 팔 지시 종료(ready 자세로 정리)")
        send(arm_pub, "ready")
        with lock:
            slots["arm"]["active"] = False

    def run_skill(act, color, gid):
        """Pi pi_pick_ik.py에 pick/place를 맡기고 끝(성공·실패) 상태를 기다림. 그동안 바퀴 VLA는 멈춤."""
        done_states = {"pick": ("picked", "missed", "error", "aborted", "not_found"),
                       "place": ("placed", "error", "aborted")}[act]
        with lock:
            state["skill_busy"] = True
            seq0 = state.get("pick_seq", 0)
        send(drive_pub, "stop")
        task = {"action": act}
        if act == "pick":
            task["color"] = color if color in ("red", "blue", "green", "yellow") else "red"
        pick_pub.publish(String(data=json.dumps(task)))
        t0, result = time.monotonic(), "timeout"
        try:
            while time.monotonic() - t0 < 120:
                if interrupted("arm", gid):
                    pick_pub.publish(String(data=json.dumps({"action": "stop"})))
                    return "aborted"
                with lock:
                    seq, d = state.get("pick_seq", 0), state.get("pick") or {}
                if seq > seq0 and d.get("state") in done_states:
                    result = d["state"] + (f" ({d.get('message')})" if d.get("message") else "")
                    break
                if seq > seq0 and d.get("state") == "busy":
                    return "busy"
                time.sleep(0.1)
            if result == "timeout":
                say("기술", "/pick_status 응답 없음 — Pi에서 pi_pick_ik.py 실행 확인")
            return result
        finally:
            with lock:
                state["skill_busy"] = False

    def arm_loop():
        last_gid, history, sent = -1, [], []
        skill = ""
        while state["running"]:
            with lock:
                s = dict(slots["arm"]); img = state["img_b64"]; arm = dict(state["arm"])
            if not s["active"] or not s["goal"]:
                time.sleep(0.1); continue
            if s["gid"] != last_gid:
                history.clear(); sent.clear(); last_gid = s["gid"]; skill = ""
            if len(history) >= MAX_ARM_STEPS:  # 무시된 결정도 포함 → 무한 반복 방지
                arm_give_up(f"{MAX_ARM_STEPS}단계 안에 끝나지 않음"); continue
            if not arm:
                say("팔", "/arm_status 없음 — Pi에서 pi_arm_exec.py 실행 확인"); wait(2.0, "arm", s["gid"]); continue
            try:
                t0 = time.monotonic()
                plan = ollama(arm_prompt(s["goal"], arm, history, skill), img, ARM_SCHEMA)
                lat = time.monotonic() - t0
                if interrupted("arm", s["gid"]):
                    continue
                act, val = plan["action"], abs(float(plan["value"]))
                if act in SKILLS:
                    color = plan.get("color", "none")
                    if sent and sent[-1] == act and skill.startswith(("picked", "placed")):
                        history.append(f"{act}(이미 성공-무시)")
                        continue
                    say(f"팔 {lat:.1f}s", f"{plan['reason']} -> {act}" + (f" ({color})" if act == "pick" else ""))
                    sent.append(act)
                    skill = run_skill(act, color, s["gid"])
                    history.append(f"{act}({color})={skill}" if act == "pick" else f"{act}={skill}")
                    say("팔", f"{act} 결과: {skill}")
                    continue
                if act in ("left", "right"):
                    val = min(max(val, 5.0), 30.0)
                elif act in ("forward", "back", "up", "down"):
                    val = min(max(val, 5.0), 20.0)
                else:
                    val = 0.0
                history.append(f"{act}({val:.0f})" if val else act)
                say(f"팔 {lat:.1f}s", f"{plan['reason']} -> {act}" + (f" ({val:.0f}°)" if val else ""))
                if act == "done":
                    with lock:
                        slots["arm"]["active"] = False
                    continue
                # 반복 방지: 같은 자세 명령 연속 → 보내지 않고 기록만 / ready·reach 왕복 → 중단
                if act in POSE_ACTS and sent and sent[-1] == act:
                    history[-1] = f"{act}(이미 수행됨-무시)"
                    continue
                if len(sent) >= 3 and act in ("ready", "reach") and \
                        sent[-3:] in (["ready", "reach", "ready"], ["reach", "ready", "reach"]):
                    arm_give_up("ready/reach 왕복 감지"); continue
                sent.append(act)
                send(arm_pub, act, val)
                # 동작 끝날 때까지 대기 (/arm_status busy=false), 최대 8초
                wait(0.4, "arm", s["gid"])
                t1 = time.monotonic()
                while time.monotonic() - t1 < 8.0 and not interrupted("arm", s["gid"]):
                    with lock:
                        busy = state["arm"].get("busy", False)
                    if not busy:
                        break
                    time.sleep(0.1)
                wait(0.3, "arm", s["gid"])  # 카메라 영상 안정화
            except Exception as e:
                say("팔 오류", e); time.sleep(1.0)

    threading.Thread(target=drive_loop, daemon=True).start()
    threading.Thread(target=arm_loop, daemon=True).start()

    def set_goal(name, text):
        with lock:
            slots[name]["gid"] += 1
            slots[name]["goal"] = text
            slots[name]["active"] = bool(text)

    def stop(name):
        set_goal(name, "")
        if name == "drive":
            send(drive_pub, "stop")
        else:
            send(arm_pub, "stop")

    print("\n=== 병렬 VLA: 바퀴(SLAM 주행) + 팔(RealSense+매니퓰레이터) (종료: q) ===")
    print("주행: 그냥 입력 / 팔: '팔 ...' / 정지: '정지', '주행 정지', '팔 정지'\n")
    try:
        while True:
            text = input("지시 > ").strip()
            if text.lower() in ("q", "exit", "종료"):
                break
            if not text:
                continue
            if text in ("정지", "stop", "멈춰"):
                stop("drive"); stop("arm"); print("[둘 다 정지]"); continue
            if text.startswith(("팔", "arm")):
                body = text.split(None, 1)[1].lstrip(":").strip() if " " in text else ""
                if body in ("", "정지", "stop", "멈춰"):
                    stop("arm"); print("[팔 정지]"); continue
                send(arm_pub, "stop")           # 팔만 즉시 Interrupt
                set_goal("arm", body); print(f"[팔 새 지시] '{body}'"); continue
            if text.startswith("주행"):
                text = text[2:].lstrip(":").strip()
                if text in ("", "정지", "stop", "멈춰"):
                    stop("drive"); print("[주행 정지]"); continue
            send(drive_pub, "stop")             # 바퀴만 즉시 Interrupt
            set_goal("drive", text); print(f"[주행 새 지시] '{text}'")
    finally:
        send(drive_pub, "stop"); send(arm_pub, "stop")
        state["running"] = False
        time.sleep(0.3)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
