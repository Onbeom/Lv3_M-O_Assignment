#!/bin/bash
# ARM-SMOOTH R4 T1..T10 (fake firmware only). Logic at P3_LAT_MS=10; flake rate at 26 ms separately (run_r4_lat26.sh).
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
c(){ local name=$1 ov=$2; shift 2; env -u P3_HB_KEEPALIVE -u P3_WHEEL_INIT_CM -u P3_IMU_CAL_MS -u P3_POSE -u P3_PRECLAIM_HOLD P3_LAT_MS=10 "$@" ./run_r4_case.sh $name $ov 26 > /dev/null 2>&1; echo "done $name"; }
c t8_cold v3r4
c t1_wheels_restart v3r4 P3_HB_KEEPALIVE=1 P3_WHEEL_INIT_CM=8 P3_IMU_CAL_MS=5000
c t2_oldorder_v3 v3 P3_HB_KEEPALIVE=1 P3_WHEEL_INIT_CM=8 P3_IMU_CAL_MS=5000
c t3a_stale_read1 v3r4 P3_STALE_READ_N=1
c t3b_stale_read3 v3r4 P3_STALE_READ_N=3
c t3c_stale_model v3r4 P3_STALE_READ_N=4
c t4_block_at_start v3r4 P3_BLOCK_AT_START_MS=3000
c t5_goal_offset v3r4 P3_GOAL_OFFSET=0,80
c t6_second_open v3r4 P3_SECOND_OPEN_AT=5
c t9_imu_lapse v3r4 P3_IMU_CAL_MS=5000
c t10a_hb_wrap v3r4 P3_HB_LAST=255
c t10b_hb_same_v3 v3 P3_HB_LAST=0
c t10c_hb_same_v3r4 v3r4 P3_HB_LAST=0
c t5b_torque_mixed v3r4 P3_TORQUE_MIX=1,1,0,1,1 P3_GOAL_OFFSET=0,80
c t5c_gripper_goal v3r4 P3_GRIPPER_GOAL_OFFSET=1000
c t11_preclaim_holder v3r4 P3_PRECLAIM_HOLD=1
c t12_fail_after_r4 v3r4 P3_POSE=t:2048,1886,3178,1540
c t13_millis_wrap v3r4 P3_MILLIS_WRAP_AFTER_PKT_MS=150
c t14_stale_seq3 v3r4 P3_STALE_SEQ=3
c t15_late_confirm v3r4 P3_CONNECT_DELAY_MS=250 P3_STALL_ON_CONNECT_MS=200
c t16_220_dropped v3r4 P3_GOAL_OFFSET=0,20 P3_DROP_220_N=1
./t7_p0_check.sh > t7_results.jsonl 2>/dev/null; echo "done t7"
python3 check_r4.py > r4_results.json; echo "results r4_results.json"
