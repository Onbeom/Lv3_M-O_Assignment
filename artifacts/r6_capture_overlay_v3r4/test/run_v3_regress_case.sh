#!/bin/bash
# PC-only overlay v3r4 regression (copy of run_v3_cases.sh: fake r4, domain 81, probes at 16 s): real plugin (.so) + fake OpenCR on a pty. Domain 79, LOCALHOST. Every process self-ends.
# usage: run_v3_cases.sh <case> "<launch flag args>" [run_s=26]   env P3_* passed to the fake (see fake_opencr_pty_r4.py)
H=$(cd "$(dirname "$0")" && pwd); cd "$H"; O=$(cd .. && pwd); R=$(cd ../../.. && pwd)
source $R/tools/lyrical_env.bash >/dev/null 2>&1
source $O/install/setup.bash
export AMENT_PREFIX_PATH=$R/artifacts/r6_overlay_candidate_v3/prefix:$AMENT_PREFIX_PATH
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CASE=$1; FLAGS=$2; RUN=${3:-26}; OUT=out_$CASE; rm -rf $OUT; mkdir -p $OUT
LINK=$H/$OUT/opencr; POSE=t:3410,1886,3178,1540
timeout 70 python3 fake_opencr_pty_r4.py $LINK $OUT/fw.jsonl $POSE $((RUN+8)) 1 > $OUT/fw.out 2>&1 &
FW=$!; for i in $(seq 50); do [ -e $LINK ] && break; sleep .1; done
ARGS="opencr_port:=$LINK capture_frame_profile:=r6-logical-v2 rsp_joint_states_topic:=/joint_states_urdf arm_offset_j1:=0.7563 arm_offset_j2:=0.0245 arm_offset_j3:=0.6243 arm_offset_j4:=0.0276"
timeout -k 20 -s INT $RUN ros2 launch p3_capture_bringup capture_robot.launch.py mode:=hardware sensors:=false $ARGS $FLAGS > $OUT/launch.log 2>&1 &
LP=$!
sleep ${P3_PROBE_AT:-16}; [ "$P3_ARM" = 1 ] && timeout 12 python3 arm_probe.py > $OUT/arm.out 2>&1
[ "$P3_TWIST" = 1 ] && timeout 12 python3 twist_probe.py > $OUT/twist.out 2>&1
wait $LP; echo "launch_exit=$?" >> $OUT/launch.log; wait $FW
python3 summarize_v3.py $OUT
