#!/bin/bash
# Lv3 C4 4-step stop reply (12-08): after the byte copy of review/lap_ref.json, steps 4, 5a, 5b, 6 once each.
# Same commands as run_c4.sh. Stops at the first failure, no retry. No time-sensitive test runs alongside.
set -u
R=/home/pa4/waffle-mpx-lyrical; L=$R/lessons/13-react; PY=$HOME/IsaacLab/.venv/bin/python
cd $R
step(){ echo "=== $(date +%T) step $1"; }
gpu_free(){ n=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader | wc -l); [ "$n" = 0 ] || { echo "GPU busy ($n processes): stop"; nvidia-smi; exit 3; }; }
disk(){ f=$(df --output=avail -B1G $R | tail -1 | tr -d ' '); echo "disk free ${f} GiB"; [ "$f" -ge 10 ] || { echo "disk < 10 GiB: stop"; exit 4; }; }
sha256sum $L/orbit_box_head_v1_360.py $L/orbit_view_ridge_v1_360.py artifacts/orbit_train_v1_360/review/lap_ref.json
step 4; python3 $L/orbit_view_ridge_v1_360.py || { echo "step 4 failed"; exit 1; }
disk
step 5a; gpu_free; $PY $L/orbit_box_head_v1_360.py extract || { echo "step 5a failed"; exit 1; }
disk
step 5b; gpu_free; $PY $L/orbit_box_head_v1_360.py train || { echo "step 5b failed"; exit 1; }
step 6; gpu_free; ORBIT_BOX_AUG_SHIFT=1 ORBIT_BOX_RESULTS_DIR=artifacts/orbit_train_v1_360/box_view_v1_aug $PY $L/orbit_box_head_v1_360.py train || { echo "step 6 failed"; exit 1; }
echo "=== $(date +%T) C4 done"
