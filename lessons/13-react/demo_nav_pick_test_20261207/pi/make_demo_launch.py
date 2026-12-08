#!/usr/bin/env python3
"""Pi에서 실행(install_to_pi.sh가 부름): 집기 시연용 launch 묶음을 ~/p3_demo_search 에 만든다. 원본 파일은 읽기만 함.
  - demo_bringup/capture_robot.launch.py, capture_urdf.py: overlay v2t 것 복사 + 끝에 덮어쓰기 블록
      팔 한계 = LIM_R6 ∪ front·B ±.15 최소 상자(새 SHA, ENVELOPE_ID demo_pick_wide), 켤 때 범위 검사 유지,
      종료 때 팔 토크 유지는 그대로(Lv3 L1·L2).
  - pi_pick_demo.launch.py: v13l pi_capture.launch.py 복사, 경로 v13l 고정, enforce_command_limits false,
      bringup을 위 demo_bringup 것으로.
  - start_pick_demo.sh
"""
import re
from pathlib import Path
H = Path.home(); D = H / 'p3_demo_search'; R = H / 'p3_capture_runtime_v13l'
SHARE = H / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
(D / 'demo_bringup').mkdir(parents=True, exist_ok=True)
(D / 'demo_bringup/capture_robot.launch.py').write_text((SHARE / 'capture_robot.launch.py').read_text())
cu = (SHARE / 'capture_urdf.py').read_text()
import hashlib, json
R6 = [(-2.827433388230814, 2.827433388230814), (-1.790707812546182, 1.12), (-0.9424777960769379, 0.25), (-1.3, 0.35)]
FRONT, B = [0.0, -0.27303, 1.10982, -0.80752], [1.333, -0.27303, 1.10982, -0.80752]
BOX = [[min(R6[j][0], FRONT[j] - .15, B[j] - .15), max(R6[j][1], FRONT[j] + .15, B[j] + .15)] for j in range(4)]
BOX[0][1] = min(BOX[0][1], 2.375293)
BOX = [(round(a, 9), round(b, 9)) for a, b in BOX]
BOX_SHA = hashlib.sha256(json.dumps([[a, b] for a, b in BOX]).encode()).hexdigest()
assert "'require_arm_inside_limits': 'true'" in cu and 'def raw_limits' in cu and 'limits_sha()' in cu
cu += '''

# ---- DEMO PICK (12-08, Lv3 DEMO-FRONT-SMOOTH-01 L1·L2): 실제로 쓰는 한계와 그 SHA ----
# 최소 상자 = LIM_R6(URDF) ∪ front±.15 ∪ B±.15 ∪ front↔B 전이(j1만). j1 위쪽은 모터 raw < π가 되게 2.375293.
# 촬영 envelope(capture_side_v2) SHA를 주장하지 않는다. 켤 때 '범위 안' 검사(require_arm_inside_limits)는 true 유지
# → 접힘(j3 논리 1.39/1.69 > 1.25982)·크게 처진 상태에서는 켜지지 않음. enforce_command_limits false는 시연 한정.
ENVELOPE_ID = 'demo_pick_wide'
LIM_CAPTURE = __BOX__
LIMITS_SHA256 = '__BOX_SHA__'


def limits_sha(limits=None):
    limits = LIM_CAPTURE if limits is None else limits
    return hashlib.sha256(json.dumps([[round(a, 9), round(b, 9)] for a, b in limits]).encode()).hexdigest()


assert limits_sha() == LIMITS_SHA256
'''
cu = cu.replace('__BOX__', repr(BOX)).replace('__BOX_SHA__', BOX_SHA)
(D / 'demo_bringup/capture_urdf.py').write_text(cu)
(D / 'demo_bringup/limits_record.json').write_text(json.dumps(dict(envelope_id='demo_pick_wide', limits_logical=BOX, limits_sha256=BOX_SHA,
    require_arm_inside_limits=True, enforce_command_limits=False, note='Lv3 DEMO-FRONT-SMOOTH-01 L1/L2; not the capture envelope'), indent=1))
la = (R / 'pi_capture.launch.py').read_text()
n = 0
for a, b in ((r"sys.path.insert(0, str(Path(__file__).resolve().parent))", f'sys.path.insert(0, "{R}")'),
             (r"'enforce_command_limits': 'true',", "'enforce_command_limits': 'false',  # DEMO PICK"),
             ("os.path.join(\n            get_package_share_directory('p3_capture_bringup'), 'launch', 'capture_robot.launch.py')",
              f"'{D}/demo_bringup/capture_robot.launch.py'")):
    if a in la:
        la = la.replace(a, b); n += 1
la, k = re.subn(r'^SCRIPT_DIR = .*$', f'SCRIPT_DIR = "{R}"', la, flags=re.M)
if n != 3 or k != 1:
    raise SystemExit(f'pi_capture.launch.py 모양이 예상과 다름(치환 {n}/3, SCRIPT_DIR {k}/1) → 만들지 않음')
(D / 'pi_pick_demo.launch.py').write_text(la)
compile(la, 'pi_pick_demo.launch.py', 'exec'); compile(cu, 'capture_urdf.py', 'exec')
(D / 'start_pick_demo.sh').write_text(f'''#!/usr/bin/env bash
# [시연] 집기용 launch: start_capture_v2t.sh와 같되 팔 한계 = demo_pick_wide 상자(정면·B 자세에서 켬, 접힘이면 거부), 명령 한계 enforce 끔. Ctrl+C면 바퀴 OFF, 팔 토크 유지.
set -e
CAPTURE_RUNTIME_DIR={R}
source "$CAPTURE_RUNTIME_DIR/capture_env_v2t.bash"
for pkg in p3_capture_hardware p3_capture_bringup; do
  [[ "$(ros2 pkg prefix "$pkg")" == "$HOME/p3_capture_overlay_v2t/install/$pkg" ]] || {{ echo "중단: $pkg 가 새 드라이버(v2t)가 아님"; exit 1; }}
done
export ROS_LOG_DIR=/dev/shm/ros_log
PROFILE_SHA="$(sha256sum "$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d " " -f 1)"
# 12-08: 이 launch에서 찍는 기록 사진은 한 폴더(search_spin이 CURRENT를 읽음). PC로 옮긴 뒤 지우는 것은 PC의 pull_photos.sh
PD="$HOME/p3_demo_search/photos/launch_$(date +%y%m%d%H%M%S)"; mkdir -p "$PD"; echo "$PD" > "$HOME/p3_demo_search/photos/CURRENT"
echo "기록 사진 폴더: $PD"
exec ros2 launch $HOME/p3_demo_search/pi_pick_demo.launch.py orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
''')
(D / 'start_pick_demo.sh').chmod(0o755)
print('demo launch 묶음 완료:', sorted(p.name for p in D.iterdir()))
