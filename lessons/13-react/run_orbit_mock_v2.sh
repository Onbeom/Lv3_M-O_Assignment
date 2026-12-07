#!/usr/bin/env bash
# orbit_simple.py ROS 모의 시험(PC, 하드웨어 없음, 도메인 78, CycloneDDS). 사용: bash run_orbit_mock_v2.sh OUTDIR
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
  local ROIARG="--roi auto"; [[ "${ORBIT:-}" == orbit_simple.py ]] && ROIARG="--roi $roi"
  echo "== $name $ROIARG" | tee "$OUT/$name.orbit.out"
  if [[ -n "${INT_AFTER:-}" ]]; then   # Ctrl+C 시나리오: 원주 중 SIGINT
    python3 "$HERE/${ORBIT:-orbit_simple_v2.py}" --item mock --orientation "$name" $ROIARG --out "$OUT/runs" $oargs >> "$OUT/$name.orbit.out" 2>&1 &
    local op=$!; sleep "$INT_AFTER"; kill -INT "$op"; wait "$op"; echo "rc=$?" >> "$OUT/$name.orbit.out"
  else
    timeout 220 python3 "$HERE/${ORBIT:-orbit_simple_v2.py}" --item mock --orientation "$name" $ROIARG --out "$OUT/runs" $oargs >> "$OUT/$name.orbit.out" 2>&1
    echo "rc=$?" >> "$OUT/$name.orbit.out"
  fi
  if tr '\0' '\n' < "/proc/$mp/environ" 2>/dev/null | grep -qx ROS_DOMAIN_ID=78; then kill -INT "$mp"; fi
  wait "$mp" 2>/dev/null
  tail -4 "$OUT/$name.orbit.out"
}
# 실물 12-07 값: 회전 11% 부족, 제자리 회전 .08 미만은 안 움직임
REAL="--target 0.15,0.60 --wz-bias=-0.11 --wz-dead 0.08 --arena=-1.6,2.0,-1.2,2.2"
CASES="${2:-real still stilldrop sag pole jsdrop gone lying ctrlc}"
for c in $CASES; do case $c in
real) run_case real "$REAL" "" ;;
still) run_case still "$REAL" "--still 30" ;;
stilldrop) run_case stilldrop "$REAL --js-stop-at 25" "--still 30" ;;
v1real) ORBIT=orbit_simple.py run_case v1real "--target 0.05,0.60 --wz-bias=-0.11 --arena=-1.6,2.0,-1.2,2.2" "" ;;
sag) run_case sag "$REAL --sag-at 30" "" ;;
pole) run_case pole "$REAL --pole 0.15,1.20" "" ;;
jsdrop) run_case jsdrop "$REAL --js-stop-at 35" "" ;;
gone) run_case gone "$REAL --gone-at 35" "" ;;
lying) run_case lying "$REAL --height 0.045 --radius 0.03" "" ;;
ctrlc) INT_AFTER=40 run_case ctrlc "$REAL" "" ;;
esac; done
