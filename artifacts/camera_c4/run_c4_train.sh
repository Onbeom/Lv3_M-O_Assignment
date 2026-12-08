#!/bin/bash
# C4 steps 5b and 6 (once each) after run_c4_resume.sh stopped at the 5b GPU gate (another session's ollama
# llama-server held the GPU; 5b had not started). Waits until no compute process for 30 s in a row, then runs.
set -u
R=/home/pa4/waffle-mpx-lyrical; L=$R/lessons/13-react; PY=$HOME/IsaacLab/.venv/bin/python
cd $R
n(){ nvidia-smi --query-compute-apps=pid --format=csv,noheader | wc -l; }
wait_free(){ local ok=0; while [ $ok -lt 6 ]; do if [ "$(n)" = 0 ]; then ok=$((ok+1)); else ok=0; fi; sleep 5; done; echo "GPU free 30 s at $(date +%T)"; }
gpu_free(){ [ "$(n)" = 0 ] || { echo "GPU busy: stop"; nvidia-smi; exit 3; }; }
sha256sum $L/orbit_box_head_v1_360.py
wait_free
echo "=== $(date +%T) step 5b"; gpu_free; $PY $L/orbit_box_head_v1_360.py train || { echo "step 5b failed"; exit 1; }
wait_free
echo "=== $(date +%T) step 6"; gpu_free; ORBIT_BOX_AUG_SHIFT=1 ORBIT_BOX_RESULTS_DIR=artifacts/orbit_train_v1_360/box_view_v1_aug $PY $L/orbit_box_head_v1_360.py train || { echo "step 6 failed"; exit 1; }
echo "=== $(date +%T) C4 done"
