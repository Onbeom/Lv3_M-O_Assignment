#!/usr/bin/env bash
# PC에서 실행: Pi 기록 사진(~/p3_demo_search/photos/launch_*, nolaunch_*)을 PC로 옮기고, 같은지(sha256) 확인된 폴더만 Pi에서 지운다.
#  - launch(ros2_control_node)가 켜져 있으면 아무것도 지우지 않는다(복사만).
#  - 저장 위치: ~/waffle-mpx-lyrical/artifacts/demo_photos/<폴더 이름>/
# 사용: bash pull_photos.sh   (Pi 주소 P3_PI, 기본 pa23@pa23.local)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
DST="$HOME/waffle-mpx-lyrical/artifacts/demo_photos"
mkdir -p "$DST"
# pa23.local 이름 해석이 가끔 끊김(12-08) → 최대 10초 다시 시도. 주소가 바뀌어도 이름으로 찾는다.
HOST="${PI#*@}"
for i in $(seq 10); do getent hosts "$HOST" >/dev/null && break; [ "$i" = 10 ] && { echo "$HOST 이름 해석 실패(Pi 켜짐·같은 Wi-Fi 확인)"; exit 1; }; sleep 1; done
DIRS=$(ssh "$PI" 'cd ~/p3_demo_search/photos 2>/dev/null && ls -d launch_* nolaunch_* 2>/dev/null || true')
[ -z "$DIRS" ] && { echo "Pi에 사진 폴더 없음"; exit 0; }
RUNNING=$(ssh "$PI" 'pgrep -x ros2_control_no >/dev/null && echo yes || echo no')
for d in $DIRS; do
  rsync -a "$PI:p3_demo_search/photos/$d/" "$DST/$d/"
  n_pi=$(ssh "$PI" "cd ~/p3_demo_search/photos/$d && find . -type f | wc -l")
  # 정렬은 양쪽 모두 LC_ALL=C (12-08: Pi·PC 정렬 규칙이 달라 같은 파일인데 "내용 다름"으로 나옴)
  sum_pi=$(ssh "$PI" "cd ~/p3_demo_search/photos/$d && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 -r sha256sum" | sha256sum | cut -c1-16)
  sum_pc=$(cd "$DST/$d" && find . -type f ! -name "*_depth_color.jpg" -print0 | LC_ALL=C sort -z | xargs -0 -r sha256sum | sha256sum | cut -c1-16)
  if [ "$sum_pi" != "$sum_pc" ]; then echo "$d: 내용 다름(Pi $sum_pi / PC $sum_pc) → Pi에서 안 지움"; continue; fi
  if [ "$RUNNING" = yes ]; then echo "$d: PC로 복사 확인($n_pi개), launch가 켜져 있어 Pi에서 안 지움"; continue; fi
  ssh "$PI" "rm -r -- \"\$HOME/p3_demo_search/photos/$d\""
  echo "$d: PC로 옮김($n_pi개, 확인 $sum_pc) → Pi에서 지움"
done
[ "$RUNNING" = yes ] || ssh "$PI" 'rm -f ~/p3_demo_search/photos/CURRENT'
# 보기용 컬러 depth(_depth_color.jpg)는 PC에만 만든다(위 sha 비교·Pi 삭제가 끝난 뒤라 비교에 영향 없음)
for d in $DIRS; do python3 "$(dirname "$0")/../depth_color.py" "$DST/$d" || true; done
echo "PC 위치: $DST"
