# v13i 명령 (사용자 결정 12-04: 측정 생략, 감시 모드 펴기 → 원주)
- 묶음 artifacts/pi_capture_release_v13i (SHA256SUMS c13ed36f…, approval 93ec4a8e…, review_turn user-direct-20261204-operator-watch)
- 계획 boot2 snapshot 기준: unfold e96e088d…, fold 8b762293… (시작 [2497,692,3545,2464])
- 그리퍼 하한 −0.016 m: overlay 설치본 capture_urdf.py c5889d80 → 974040fc (원본은 .v2orig로 보존), pi_arm_exec·orbit_capture_contract −.016
## PC
ssh pa23@pa23.local 'test ! -e ~/p3_capture_release_v13i && mkdir ~/p3_capture_release_v13i && echo new'
scp ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13i/* pa23@pa23.local:~/p3_capture_release_v13i/
ssh pa23@pa23.local 'cd ~/p3_capture_release_v13i && sha256sum -c SHA256SUMS --quiet && python3 -B r6_pose_operator.py verify && mkdir reports && cp -p ~/p3_capture_release_v13h/reports/capture_move_state.json reports/ && cmp reports/capture_move_state.json ~/p3_capture_release_v13h/reports/capture_move_state.json && echo READY'
ssh pa23@pa23.local 'F=~/p3_capture_overlay_v2/install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_urdf.py; echo "c5889d80ade7de4fb3a44d36d35f2ac00bc47e55e9316690be9902ed894636f2  $F" | sha256sum -c && cp -p $F $F.v2orig && echo BACKUP'
scp ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v2_grip/capture_urdf.py pa23@pa23.local:~/p3_capture_overlay_v2/install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_urdf.py
## Pi
cd ~/p3_capture_release_v13i && python3 -B r6_capture_move.py execute --kind unfold --plan move_plan_unfold_B.json --plan-sha256 e96e088d8fe66f64abe841d5b58b07d1006df158a23f6058a65329ee282cdcc5 --operator-watch
