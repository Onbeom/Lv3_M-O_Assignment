#!/usr/bin/env bash
# [시연 12-08] 접힘(또는 B) → 정면 자세(과제용, 카메라가 앞 바닥을 봄). 멈칫 없는 부드러운 펴기(smooth_arm_move.py).
# launch가 꺼진 상태에서만. 원래 v13m 촬영 펴기는 unfold_only_v13m.sh 로 보관.
set -e -o pipefail
source "$HOME/p3_capture_runtime_v13l/capture_env.bash"
exec python3 -u -B "$HOME/p3_demo_search/smooth_arm_move.py" --to front "$@"
