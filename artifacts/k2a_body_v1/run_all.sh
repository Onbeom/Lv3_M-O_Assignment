#!/bin/bash
# L3-50 K2-a 차체 칸·K2-b trace 회귀(모의·CPU만). cwd = lessons/13-react
O=../../artifacts/k2a_body_v1
rm -rf $O/run; mkdir -p $O/run
MISSION_SIM_OUT=$O/run timeout 1800 python3 -m pytest -q test_start_zone_rule_v1.py test_k2a_body_v1.py test_base_motion_gate.py test_carry_route_gate.py test_mission_sim.py > $O/tests.txt 2>&1; echo "exit=$?" >> $O/tests.txt
timeout 600 python3 -m pytest -q test_pc_all.py test_pc_all_safety.py test_pc_all_stt.py > $O/pc38.txt 2>&1; echo "exit=$?" >> $O/pc38.txt
timeout 600 python3 -m unittest test_start_zone_rule_v1 test_k2a_body_v1 test_base_motion_gate test_carry_route_gate test_carry_rules_v2 test_look_around_rules_v1 test_arm_task_ledger > $O/pure.txt 2>&1; echo "exit_pure=$?" >> $O/pure.txt
(cd nav_cfg/real_maps && timeout 300 python3 -m unittest test_realmap_world) > $O/realmap.txt 2>&1; echo "exit=$?" >> $O/realmap.txt
(cd ../.. && sha256sum lessons/13-react/start_zone_rule_v1.py lessons/13-react/test_start_zone_rule_v1.py lessons/13-react/base_motion_gate.py lessons/13-react/mission_sim_adapter.py lessons/13-react/test_mission_sim.py lessons/13-react/test_base_motion_gate.py lessons/13-react/test_k2a_body_v1.py) > $O/post_SHA256SUMS
echo done > $O/DONE
