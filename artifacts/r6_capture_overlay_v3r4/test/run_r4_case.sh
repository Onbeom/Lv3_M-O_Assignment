#!/bin/bash
# ARM-SMOOTH R4 (v3r4): real plugin (.so) + fake OpenCR r4 on a pty. PC only, domain 81, LOCALHOST, every process self-ends.
# usage: run_r4_case.sh <case> <overlay: v3r4|v3> [run_s=24]   env P3_* go to the fake (fake_opencr_pty_r4.py), P3_LAT_MS default 26
H=$(cd "$(dirname "$0")" && pwd); cd "$H"; R=$(cd ../../.. && pwd)
CASE=$1; OVN=$2; RUN=${3:-24}; OV=$R/artifacts/r6_capture_overlay_$OVN
source $R/tools/lyrical_env.bash >/dev/null 2>&1
source $OV/install/setup.bash
export AMENT_PREFIX_PATH=$R/artifacts/r6_overlay_candidate_v3/prefix:$AMENT_PREFIX_PATH
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST P3_LAT_MS=${P3_LAT_MS:-26}
OUT=out_$CASE; rm -rf $OUT; mkdir -p $OUT; LINK=$H/$OUT/opencr
timeout $((RUN+30)) python3 fake_opencr_pty_r4.py $LINK $OUT/fw.jsonl ${P3_POSE:-t:3410,1886,3178,1540} $((RUN+6)) 1 > $OUT/fw.out 2>&1 &
FW=$!; for i in $(seq 50); do [ -e $LINK ] && break; sleep .1; done
HOLD=
date +%s.%N > $OUT/launch_t0
echo $RUN > $OUT/harness_sigint_after_s   # Lv3 (12-08): timeout below sends SIGINT RUN s after launch_t0
ARGS="opencr_port:=$LINK capture_frame_profile:=r6-logical-v2 rsp_joint_states_topic:=/joint_states_urdf arm_offset_j1:=0.7563 arm_offset_j2:=0.0245 arm_offset_j3:=0.6243 arm_offset_j4:=0.0276"
timeout -k 20 -s INT $RUN ros2 launch p3_capture_bringup capture_robot.launch.py mode:=hardware sensors:=false $ARGS > $OUT/launch.log 2>&1 &
LP=$!
if [ -n "$P3_PRECLAIM_HOLD" ]; then
  # Codex R4-C: a non-flock fd opened AFTER the launch-file port check and BEFORE the plugin claim (own PID, ended
  # below): the holder waits for ros2_control_node to start (its on_init comes later), then opens the slave.
  python3 -c "
import os,sys,time
t=time.time()+15
while time.time()<t and 'ros2_control_node-2]: process started' not in open(sys.argv[4]).read(): time.sleep(.01)
fd=os.open(sys.argv[1],os.O_RDWR|os.O_NOCTTY);open(sys.argv[2],'w').write('%d %.3f'%(os.getpid(),time.time()));time.sleep(float(sys.argv[3]))" $LINK $OUT/holder.pid $((RUN+5)) $OUT/launch.log & HOLD=$!
fi
if [ -n "$P3_SECOND_OPEN_AT" ]; then sleep $P3_SECOND_OPEN_AT; python3 second_open_probe.py $LINK > $OUT/second_open.json 2>&1; fi
wait $LP; echo "launch_exit=$?" >> $OUT/launch.log
[ -n "$HOLD" ] && kill $HOLD 2>/dev/null; wait $FW
python3 summarize_r4.py $OUT
