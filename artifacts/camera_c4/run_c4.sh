#!/bin/bash
# Lv3 CAMERA-640x360-01 C4 steps 1-6, each once (prereg CAMERA_640x360_C4_PREREG.md 13b44cd8). Stops at the first failure,
# no retry. GPU steps check that no other GPU process runs (no Isaac at the same time). Disk < 10 GiB free -> stop.
set -u
R=/home/pa4/waffle-mpx-lyrical; L=$R/lessons/13-react; PY=$HOME/IsaacLab/.venv/bin/python
cd $R
step(){ echo "=== $(date +%T) step $1"; }
gpu_free(){ n=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader | wc -l); [ "$n" = 0 ] || { echo "GPU busy ($n processes): stop"; nvidia-smi; exit 3; }; }
disk(){ f=$(df --output=avail -B1G $R | tail -1 | tr -d ' '); echo "disk free ${f} GiB"; [ "$f" -ge 10 ] || { echo "disk < 10 GiB: stop"; exit 4; }; }
sha256sum $L/orbit_convert_360.py $L/orbit_ridge_v2_360.py $L/orbit_box_head_v1_360.py $L/orbit_view_ridge_v1_360.py $L/camera_c2_r1.py $L/CAMERA_640x360_C4_PREREG.md
disk
step 1; python3 $L/orbit_convert_360.py || { echo "step 1 failed"; exit 1; }
disk
step 2; (source tools/lyrical_env.bash >/dev/null 2>&1; python3 $L/camera_c2_r1.py --src $L --data artifacts/orbit_real_v1_360 --index artifacts/orbit_train_v1_360/index_v1c_360.jsonl --out artifacts/camera_c2/r2_after_360.json) || echo "step 2 failed (reported, pipeline continues: R2 is a check, not an input)"
step 3a; gpu_free; $PY $L/orbit_ridge_v2_360.py extract || { echo "step 3a failed"; exit 1; }
step 3b; $PY $L/orbit_ridge_v2_360.py fit || { echo "step 3b failed"; exit 1; }
step 4; python3 $L/orbit_view_ridge_v1_360.py || { echo "step 4 failed"; exit 1; }
disk
step 5a; gpu_free; $PY $L/orbit_box_head_v1_360.py extract || { echo "step 5a failed"; exit 1; }
disk
step 5b; gpu_free; $PY $L/orbit_box_head_v1_360.py train || { echo "step 5b failed"; exit 1; }
step 6; gpu_free; ORBIT_BOX_AUG_SHIFT=1 ORBIT_BOX_RESULTS_DIR=artifacts/orbit_train_v1_360/box_view_v1_aug $PY $L/orbit_box_head_v1_360.py train || { echo "step 6 failed"; exit 1; }
echo "=== $(date +%T) C4 done"
