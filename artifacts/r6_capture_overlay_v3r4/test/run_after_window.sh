#!/bin/bash
# Lv3 R4 window condition (12-08): R4 cases (now 22) then 26 ms cold starts (6). Sequential, PC only, domain 81.
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
./run_r4_all.sh
for i in 1 2 3 4 5 6; do env -u P3_HB_KEEPALIVE P3_LAT_MS=26 P3_IMU_CAL_MS=1500 ./run_r4_case.sh lat26_cold_$i v3r4 22 > /dev/null 2>&1
  python3 -c "
import json,re;s=json.load(open('out_lat26_cold_$i/summary.json'))
L=open('out_lat26_cold_$i/launch.log',errors='replace').read()
print($i, s['activated'], [l[l.find('P3'):][:90] for l in s['fatal'] if 'P3' in l][:1], s['commit_count'], re.findall(r'(\w+ [\w-]+) arm hold = present verified \[[^]]*\] \(220 sent (\d+) ms', L))"; done > lat26_results.txt
echo all-after-window-done
