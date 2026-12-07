#!/usr/bin/env bash
# orbit_simple.py ROS 모의 시험(PC, 하드웨어 없음, 도메인 78, CycloneDDS). 사용: bash run_orbit_mock.sh OUTDIR
# 경우: normal(한 바퀴) / sag(20 s 뒤 팔 처짐 → arm_moved) / wall(벽 가까움 → 감속·front_obstacle)
OUT="${1:?OUTDIR}"; mkdir -p "$OUT"
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../../tools/lyrical_env.bash" >/dev/null 2>&1
set -u   # ROS setup 파일은 set -u에서 깨지므로 그 뒤에 켬
export ROS_DOMAIN_ID=78 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
[[ -f "$HOME/.config/cyclonedds/cyclonedds_rx.xml" ]] && export CYCLONEDDS_URI="file://$HOME/.config/cyclonedds/cyclonedds_rx.xml"
run_case() {  # name, mock args, orbit args
  local name="$1" margs="$2" oargs="$3"
  python3 "$HERE/orbit_simple_mock.py" $margs --print-roi --log "$OUT/$name.mock.json" > "$OUT/$name.mock.out" 2>&1 &
  local mp=$!
  sleep 4
  local roi; roi="$(grep -o 'ROI [0-9,]*' "$OUT/$name.mock.out" | head -1 | cut -d' ' -f2)"
  # ROI를 사방 25 px 넓혀 바닥이 섞이게(높이 거름 시험)
  roi="$(python3 -c "x,y,w,h=map(int,'$roi'.split(','));print(f'{max(0,x-25)},{max(0,y-25)},{w+50},{h+50}')")"
  echo "== $name ROI $roi" | tee "$OUT/$name.orbit.out"
  if [[ -n "${INT_AFTER:-}" ]]; then   # Ctrl+C 시나리오: 원주 중 SIGINT
    python3 "$HERE/orbit_simple.py" --item mock --orientation "$name" --roi "$roi" --out "$OUT/runs" $oargs >> "$OUT/$name.orbit.out" 2>&1 &
    local op=$!; sleep "$INT_AFTER"; kill -INT "$op"; wait "$op"; echo "rc=$?" >> "$OUT/$name.orbit.out"
  else
    timeout 220 python3 "$HERE/orbit_simple.py" --item mock --orientation "$name" --roi "$roi" --out "$OUT/runs" $oargs >> "$OUT/$name.orbit.out" 2>&1
    echo "rc=$?" >> "$OUT/$name.orbit.out"
  fi
  if tr '\0' '\n' < "/proc/$mp/environ" 2>/dev/null | grep -qx ROS_DOMAIN_ID=78; then kill -INT "$mp"; fi
  wait "$mp" 2>/dev/null
  tail -4 "$OUT/$name.orbit.out"
}
CASES="${2:-normal sag wall block blockforce jsdrop pole ctrlc}"   # 두 번째 인자로 일부만
for c in $CASES; do case $c in
normal) run_case normal "--target 0.15,0.48" "" ;;
sag) run_case sag "--target 0.15,0.48 --sag-at 25" "" ;;
wall) run_case wall "--target 0.15,0.48 --arena=-1.0,0.95,-0.8,1.4" "" ;;
block) run_case block "--target 0.15,0.48 --arena=-1.0,0.78,-0.8,1.4" "" ;;
jsdrop) run_case jsdrop "--target 0.15,0.48 --js-stop-at 30" "" ;;
pole) run_case pole "--target 0.15,0.48 --pole 0.15,1.05" "" ;;
ctrlc) INT_AFTER=35 run_case ctrlc "--target 0.15,0.48" "" ;;
blockforce) run_case blockforce "--target 0.15,0.48 --arena=-1.0,0.78,-0.8,1.4" "--no-ring-check" ;;
esac; done
