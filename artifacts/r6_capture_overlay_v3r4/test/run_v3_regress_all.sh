#!/bin/bash
# overlay v3 PTY case set re-run on v3r4 + fake r4 (P3_LAT_MS 0 like the original v3 runs unless set). Results -> regress_results.json
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
c(){ local name=$1 flags=$2; shift 2; env "$@" ./run_v3_regress_case.sh rg_$name "$flags" 30 > /dev/null 2>&1; echo "done $name"; }
c b1off "" P3_ARM=1
c b1on_rb "single_write_joint_goal:=true verify_joint_goal_readback:=true" P3_ARM=1
c drop_profile "" P3_DROP_PROFILE=1
c silent_rd "" P3_SILENT_RD=1
c twist "" P3_TWIST=1
c cal1500 "" P3_IMU_CAL_MS=1500
c cal5000 "" P3_IMU_CAL_MS=5000
c cal7000 "" P3_IMU_CAL_MS=7000
c rxdrop "" P3_RX_DROP_AFTER=150
c wxdrop "" P3_WX_DROP_AFTER=40
c ping_fail "" P3_PING_FAIL=1
c ping_late "" P3_PING_LATE_MS=60
c rb_mm1 "single_write_joint_goal:=true verify_joint_goal_readback:=true" P3_ARM=1 P3_RB_MISMATCH=1
c rb_mmall "single_write_joint_goal:=true verify_joint_goal_readback:=true" P3_ARM=1 P3_RB_MISMATCH=all
echo all-done
