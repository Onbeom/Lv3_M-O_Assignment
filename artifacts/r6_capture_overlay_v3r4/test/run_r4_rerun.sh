#!/bin/bash
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
c(){ local name=$1 ov=$2; shift 2; env -u P3_HB_KEEPALIVE -u P3_WHEEL_INIT_CM -u P3_IMU_CAL_MS P3_LAT_MS=10 "$@" ./run_r4_case.sh $name $ov 26 > /dev/null 2>&1; echo "done $name"; }
c t3a_stale_read1 v3r4 P3_STALE_READ_N=1
c t3b_stale_read3 v3r4 P3_STALE_READ_N=3
c t3c_stale_model v3r4 P3_STALE_READ_N=4
c t10a_hb_wrap v3r4 P3_HB_LAST=255
c t10b_hb_same_v3 v3 P3_HB_LAST=0
c t10c_hb_same_v3r4 v3r4 P3_HB_LAST=0
for o in out_*/; do python3 summarize_r4.py ${o%/} > /dev/null; done
python3 check_r4.py > r4_results.json; echo results
