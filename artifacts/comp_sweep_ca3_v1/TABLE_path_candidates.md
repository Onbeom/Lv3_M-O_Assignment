## j3 catch (held pose [2589,715,3509,2513]) — model check

Pair rule = capture_move_plan_v2.check_pose (arm self-collision non-adjacent pairs ARE included; adjacent pairs (link2~link3, link3~link4, link4~link5, link5~gripper/bracket/camera, base_link~link1, link1~link2 ...) are NOT). Full list: path_candidates.json `pairs_at_held_pose_83mm`.

### j3 3531 -> 3420 (j2 715), min over kept pairs, lidar 83 mm, grip .010 (checker)

| j1 | j4 | j3=3531 | 3519 | 3511 | 3507 | 3499 | 3479 | 3451 | 3420 | pairs < 30 mm closing into 3500..3520 |
|---|---|---|---|---|---|---|---|---|---|---|
| 2589 | 2513 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | none |
| 2589 | 2441 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | none |
| 2782 | 2513 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | none |
| 2782 | 2441 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | -1000 base_link~link3 | none |

### self-contact depth PROXY along j3 (arm-vertex depth inside the other link's CONVEX HULL, mm; over-estimates, trend only)

| j1 | j4 | grip | pair:side | 3531 | 3519 | 3511 | 3507 | 3499 | 3479 | 3451 | 3420 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2589 | 2513 | checker_.010 | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2589 | 2513 | checker_.010 | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2589 | 2513 | checker_.010 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2513 | checker_.010 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2513 | checker_.010 | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2589 | 2513 | checker_.010 | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2589 | 2513 | tick1911_.0032 | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2589 | 2513 | tick1911_.0032 | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2589 | 2513 | tick1911_.0032 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2513 | tick1911_.0032 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2513 | tick1911_.0032 | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2589 | 2513 | tick1911_.0032 | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2589 | 2513 | tick1167_.0203->.019(urdf max) | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2589 | 2441 | checker_.010 | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2589 | 2441 | checker_.010 | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2589 | 2441 | checker_.010 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2441 | checker_.010 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2441 | checker_.010 | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2589 | 2441 | checker_.010 | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |
| 2589 | 2441 | tick1911_.0032 | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2589 | 2441 | tick1911_.0032 | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2589 | 2441 | tick1911_.0032 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2441 | tick1911_.0032 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2441 | tick1911_.0032 | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2589 | 2441 | tick1911_.0032 | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2589 | 2441 | tick1167_.0203->.019(urdf max) | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |
| 2782 | 2513 | checker_.010 | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2782 | 2513 | checker_.010 | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2782 | 2513 | checker_.010 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2513 | checker_.010 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2513 | checker_.010 | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2782 | 2513 | checker_.010 | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2782 | 2513 | tick1911_.0032 | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2782 | 2513 | tick1911_.0032 | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2782 | 2513 | tick1911_.0032 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2513 | tick1911_.0032 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2513 | tick1911_.0032 | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2782 | 2513 | tick1911_.0032 | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link5 in hull(link2) | 10.02 | 11.26 | 11.99 | 12.27 | 12.67 | 12.59 | 11.05 | 7.22 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link2 in hull(link5) | 27.67 | 27.51 | 27.46 | 27.36 | 27.33 | 26.96 | 23.39 | 17.9 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link5 in hull(link3) | 7.0 | 7.74 | 8.52 | 8.82 | 9.29 | 9.33 | 7.66 | 6.5 |
| 2782 | 2513 | tick1167_.0203->.019(urdf max) | link3 in hull(link5) | 25.04 | 25.02 | 24.91 | 24.95 | 25.0 | 23.92 | 20.03 | 14.54 |
| 2782 | 2441 | checker_.010 | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2782 | 2441 | checker_.010 | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2782 | 2441 | checker_.010 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2441 | checker_.010 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2441 | checker_.010 | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2782 | 2441 | checker_.010 | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |
| 2782 | 2441 | tick1911_.0032 | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2782 | 2441 | tick1911_.0032 | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2782 | 2441 | tick1911_.0032 | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2441 | tick1911_.0032 | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2441 | tick1911_.0032 | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2782 | 2441 | tick1911_.0032 | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link5 in hull(link2) | 9.09 | 10.03 | 10.42 | 10.55 | 10.62 | 9.9 | 7.82 | 3.85 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link2 in hull(link5) | 27.15 | 27.06 | 26.83 | 26.93 | 26.81 | 25.8 | 21.08 | 15.33 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link4 in hull(link2) | 20.31 | 18.5 | 16.96 | 16.18 | 14.64 | 11.61 | 7.78 | 5.72 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link2 in hull(link4) | 21.03 | 20.81 | 20.51 | 19.82 | 19.97 | 19.64 | 15.88 | 10.9 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link5 in hull(link3) | 7.0 | 7.0 | 7.3 | 7.5 | 7.5 | 7.5 | 7.0 | 6.51 |
| 2782 | 2441 | tick1167_.0203->.019(urdf max) | link3 in hull(link5) | 24.42 | 24.68 | 24.38 | 24.47 | 24.17 | 22.39 | 17.73 | 11.98 |

### candidates from the held pose (first moves at <= 4 ticks; rest = path_from_present at <= 1 deg, grip .010)

| cand | grip | lidar | first: min not-engaged mm (pair) | engaged closing / deeper / new contacts | link5 in hull(link2) start/max/end | rest min not-engaged | pass first / rest |
|---|---|---|---|---|---|---|---|
| a_j4_to_2441_then_j3 | checker_.010 | lidar_75mm | 13.73 (base_link~link4) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.69 (base_scan~link3) | FAIL / ok |
| a_j4_to_2441_then_j3 | checker_.010 | lidar_83mm | 13.73 (base_link~link4) | base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| a_j4_to_2441_then_j3 | checker_.010 | lidar_91mm | 13.73 (base_link~link4) | base_scan~link5, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1911_.0032 | lidar_75mm | 13.73 (base_link~link4) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.69 (base_scan~link3) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1911_.0032 | lidar_83mm | 13.73 (base_link~link4) | base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1911_.0032 | lidar_91mm | 13.73 (base_link~link4) | base_scan~link5, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1167_.0203->.019(urdf max) | lidar_75mm | 11.01 (base_scan~gripper_left_link) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.69 (base_scan~link3) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1167_.0203->.019(urdf max) | lidar_83mm | 11.01 (base_scan~gripper_left_link) | base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| a_j4_to_2441_then_j3 | tick1167_.0203->.019(urdf max) | lidar_91mm | 11.01 (base_scan~gripper_left_link) | base_scan~link5, base_scan~gripper_right_link deeper | 12.13/12.13/0.0 | 13.73 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | checker_.010 | lidar_75mm | 13.38 (base_link~link4) | base_scan~gripper_right_link deeper, base_scan~link5 deeper | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | checker_.010 | lidar_83mm | 13.38 (base_link~link4) | base_scan~gripper_right_link deeper | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | checker_.010 | lidar_91mm | 13.38 (base_link~link4) | base_scan~link5, base_scan~gripper_right_link deeper, base_scan~link5 NEW | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1911_.0032 | lidar_75mm | 13.38 (base_link~link4) | base_scan~gripper_right_link deeper, base_scan~link5 deeper | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1911_.0032 | lidar_83mm | 13.38 (base_link~link4) | base_scan~gripper_right_link deeper | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1911_.0032 | lidar_91mm | 13.38 (base_link~link4) | base_scan~link5, base_scan~gripper_right_link deeper, base_scan~link5 NEW | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1167_.0203->.019(urdf max) | lidar_75mm | 11.01 (base_scan~gripper_left_link) | base_scan~gripper_right_link, base_scan~gripper_right_link deeper, base_scan~link5 deeper, base_scan~gripper_right_link NEW | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1167_.0203->.019(urdf max) | lidar_83mm | 11.01 (base_scan~gripper_left_link) | base_scan~gripper_right_link, base_scan~gripper_right_link deeper, base_scan~gripper_right_link NEW | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| b_j1_to_2782_then_j3 | tick1167_.0203->.019(urdf max) | lidar_91mm | 11.01 (base_scan~gripper_left_link) | base_scan~link5, base_scan~gripper_right_link, base_scan~gripper_right_link deeper, base_scan~gripper_right_link NEW, base_scan~link5 NEW | 12.13/12.83/0.6 | 13.38 (base_link~link4) | FAIL / ok |
| c_path_from_present_j3_first | checker_.010 | lidar_75mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.69 (base_scan~link3) | ok / ok |
| c_path_from_present_j3_first | checker_.010 | lidar_83mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| c_path_from_present_j3_first | checker_.010 | lidar_91mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| c_path_from_present_j3_first | tick1911_.0032 | lidar_75mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.69 (base_scan~link3) | ok / ok |
| c_path_from_present_j3_first | tick1911_.0032 | lidar_83mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| c_path_from_present_j3_first | tick1911_.0032 | lidar_91mm | 13.73 (base_link~link4) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| c_path_from_present_j3_first | tick1167_.0203->.019(urdf max) | lidar_75mm | 10.93 (base_scan~gripper_left_link) | - | 12.13/12.83/0.6 | 13.69 (base_scan~link3) | ok / ok |
| c_path_from_present_j3_first | tick1167_.0203->.019(urdf max) | lidar_83mm | 10.93 (base_scan~gripper_left_link) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| c_path_from_present_j3_first | tick1167_.0203->.019(urdf max) | lidar_91mm | 10.93 (base_scan~gripper_left_link) | - | 12.13/12.83/0.6 | 13.73 (base_link~link4) | ok / ok |
| d_j4_to_2585_then_j3 | checker_.010 | lidar_75mm | 13.73 (base_link~link4) | base_scan~gripper_left_link, base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.69 (base_scan~link3) | FAIL / ok |
| d_j4_to_2585_then_j3 | checker_.010 | lidar_83mm | 13.73 (base_link~link4) | base_scan~gripper_left_link, base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
| d_j4_to_2585_then_j3 | checker_.010 | lidar_91mm | 13.73 (base_link~link4) | base_scan~gripper_left_link, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1911_.0032 | lidar_75mm | 13.73 (base_link~link4) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.69 (base_scan~link3) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1911_.0032 | lidar_83mm | 13.73 (base_link~link4) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1911_.0032 | lidar_91mm | 13.73 (base_link~link4) | base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1167_.0203->.019(urdf max) | lidar_75mm | 10.52 (base_scan~gripper_left_link) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.69 (base_scan~link3) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1167_.0203->.019(urdf max) | lidar_83mm | 10.52 (base_scan~gripper_left_link) | base_scan~link5 deeper, base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
| d_j4_to_2585_then_j3 | tick1167_.0203->.019(urdf max) | lidar_91mm | 10.83 (base_scan~gripper_left_link) | base_scan~gripper_right_link deeper | 12.13/15.24/4.99 | 13.73 (base_link~link4) | FAIL / ok |
