#!/usr/bin/env bash
# PC에서 실행: Pi ~/p3_demo_search/ 에 집기·수거함 시연 파일 설치 (12-07 시연판 재현, 실물 미검증 초안).
#  - search_spin.py 복사
#  - pi_pick_demo.launch.py: Pi의 ~/p3_capture_runtime_v13l/pi_capture.launch.py 복사본에서
#    경로를 v13l로 고정하고 enforce_command_limits만 false (팔이 촬영 범위 밖 집기 자세로 갈 수 있게)
#  - start_pick_demo.sh: start_capture_v2t.sh와 같되 위 launch를 씀 (켤 때 팔이 B 자세여야 함)
# 사용(PC에서, Pi 아님): P3_PI=pa23@pa23.local bash pi/install_to_pi.sh   (P3_PI 없으면 기본 pa23@10.2.150.147 — 부팅마다 바뀔 수 있음)
set -euo pipefail
PI="${P3_PI:-pa23@10.2.150.147}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ssh "$PI" 'mkdir -p ~/p3_demo_search'
scp -q "$HERE/search_spin.py" "$PI:p3_demo_search/"
ssh "$PI" 'set -e; cd ~/p3_demo_search; cp ~/p3_capture_runtime_v13l/pi_capture.launch.py pi_pick_demo.launch.py
R=$HOME/p3_capture_runtime_v13l
sed -i "s|sys.path.insert(0, str(Path(__file__).resolve().parent))|sys.path.insert(0, \"$R\")|; s|^SCRIPT_DIR = .*|SCRIPT_DIR = \"$R\"|; s|.enforce_command_limits.: .true.,|\x27enforce_command_limits\x27: \x27false\x27,  # DEMO PICK: arm may leave LIM_CAPTURE|" pi_pick_demo.launch.py
grep -q "enforce_command_limits\x27: \x27false\x27" pi_pick_demo.launch.py || { echo "launch 치환 실패"; exit 1; }
cat > start_pick_demo.sh <<EOF
#!/usr/bin/env bash
# DEMO: same as start_capture_v2t.sh but arm command limits OFF (pick demo). Arm must start at pose B (activation check stays).
set -e
CAPTURE_RUNTIME_DIR=$R
source "\$CAPTURE_RUNTIME_DIR/capture_env_v2t.bash"
for pkg in p3_capture_hardware p3_capture_bringup; do
  [[ "\$(ros2 pkg prefix "\$pkg")" == "\$HOME/p3_capture_overlay_v2t/install/\$pkg" ]] || { echo "중단: \$pkg 가 새 드라이버(v2t)가 아님"; exit 1; }
done
export ROS_LOG_DIR=/dev/shm/ros_log
PROFILE_SHA="\$(sha256sum "\$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d " " -f 1)"
exec ros2 launch \$HOME/p3_demo_search/pi_pick_demo.launch.py orbit_profile_file:="\$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="\$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
EOF
chmod +x start_pick_demo.sh
python3 -c "import ast;ast.parse(open(\"pi_pick_demo.launch.py\").read());ast.parse(open(\"search_spin.py\").read())"
echo "Pi 설치 완료: $(ls ~/p3_demo_search | tr "\n" " ")"'
