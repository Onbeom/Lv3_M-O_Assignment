#!/usr/bin/env bash
# PC에서 실행: Pi에 집기·수거함 시연 파일 설치 (실물 미검증 초안, Lv3 검토 대상).
#  ~/p3_demo_search/ : search_spin.py, smooth_arm_move.py, make_demo_launch.py → (Pi에서 실행) pi_pick_demo.launch.py,
#                      demo_bringup/(팔 명령 한계·켤 때 범위 검사 끔), start_pick_demo.sh
#  drive_mode_evidence.py → drive_mode_evidence.json (v13m 실물 breakaway 표, smooth_arm_move가 확인)
#  ~/p3_capture_runtime_v13l/ : unfold_only.sh(정면), unfold_only_capture.sh(촬영 B). 원래 unfold_only.sh는 처음 한 번 unfold_only_v13m.sh로 보관.
# 사용(PC에서): bash pi/install_to_pi.sh   (Pi 주소 P3_PI, 기본 pa23@pa23.local)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ssh "$PI" 'mkdir -p ~/p3_demo_search'
scp -q "$HERE/search_spin.py" "$HERE/smooth_arm_move.py" "$HERE/make_demo_launch.py" "$HERE/drive_mode_evidence.py" "$PI:p3_demo_search/"
scp -q "$HERE/unfold_only.sh" "$PI:p3_demo_search/unfold_only.sh.new"
scp -q "$HERE/unfold_only_capture.sh" "$PI:p3_demo_search/unfold_only_capture.sh.new"
ssh "$PI" 'set -e; cd ~/p3_demo_search; python3 make_demo_launch.py
python3 drive_mode_evidence.py
R=$HOME/p3_capture_runtime_v13l
[ -e "$R/unfold_only_v13m.sh" ] || cp -p "$R/unfold_only.sh" "$R/unfold_only_v13m.sh"
mv unfold_only.sh.new "$R/unfold_only.sh"; mv unfold_only_capture.sh.new "$R/unfold_only_capture.sh"; chmod +x "$R"/unfold_only*.sh
for f in search_spin.py smooth_arm_move.py; do python3 -c "import ast,sys;ast.parse(open(sys.argv[1]).read())" $f; done
grep -q "p3_capture_release_v13m/r6_capture_move.py" "$R/unfold_only_v13m.sh" || { echo "보관본 unfold_only_v13m.sh 내용 이상"; exit 1; }
echo "Pi 설치 완료: $(ls ~/p3_demo_search | tr "\n" " ") / $(ls $R/unfold_only*.sh | xargs -n1 basename | tr "\n" " ")"'
