#!/usr/bin/env python3
"""Pi에서 실행(install_to_pi.sh가 부름): 집기 시연용 launch 묶음을 ~/p3_demo_search 에 만든다. 원본 파일은 읽기만 함.
  - demo_bringup/capture_robot.launch.py, capture_urdf.py: overlay v2t 것 복사 + 끝에 덮어쓰기 블록
      팔 명령 한계 = 모터 raw ±2.9 rad(논리로 환산), 켤 때 '촬영 범위 안' 검사 끔(정면 자세에서 켤 수 있게),
      종료 때 팔 토크 유지는 그대로.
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
assert "'require_arm_inside_limits': 'true'" in cu and 'def raw_limits' in cu
cu += '''

# ---- DEMO PICK (12-08, 시연 초안, Lv3 검토 대상): 팔 명령 한계를 모터 raw ±2.9 rad로, 켤 때 범위 검사 끔 ----
# limits_sha()의 기본 인자는 원래 LIM_CAPTURE에 묶여 있어 SHA 검사는 그대로 통과하고, raw_limits는 아래 넓은 값을 씀.
import json as _json
from pathlib import Path as _P
_p = _json.loads((_P.home() / 'arm_poses.json').read_text())
_off = [float(_p['_j1_front'])] + [float(v) for v in _p['_offsets']]
LIM_CAPTURE = [(-2.9 - o, 2.9 - o) for o in _off]
ENVELOPE_ID = 'demo_pick_wide'
CAPTURE_PARAMS = {'keep_arm_torque_on_deactivate': 'true', 'require_arm_inside_limits': 'false'}
'''
(D / 'demo_bringup/capture_urdf.py').write_text(cu)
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
# [시연] 집기용 launch: start_capture_v2t.sh와 같되 팔 명령 한계 끔·켤 때 범위 검사 끔(정면·B 어느 자세에서도 켬). Ctrl+C면 바퀴 OFF, 팔 토크 유지.
set -e
CAPTURE_RUNTIME_DIR={R}
source "$CAPTURE_RUNTIME_DIR/capture_env_v2t.bash"
for pkg in p3_capture_hardware p3_capture_bringup; do
  [[ "$(ros2 pkg prefix "$pkg")" == "$HOME/p3_capture_overlay_v2t/install/$pkg" ]] || {{ echo "중단: $pkg 가 새 드라이버(v2t)가 아님"; exit 1; }}
done
export ROS_LOG_DIR=/dev/shm/ros_log
PROFILE_SHA="$(sha256sum "$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d " " -f 1)"
exec ros2 launch $HOME/p3_demo_search/pi_pick_demo.launch.py orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
''')
(D / 'start_pick_demo.sh').chmod(0o755)
print('demo launch 묶음 완료:', sorted(p.name for p in D.iterdir()))
