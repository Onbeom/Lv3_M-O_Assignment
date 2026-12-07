# 단계1 명령 (Lv3 L3-15 승인 범위: P0~P4 v3 → v13d 복사 → 펴기·접기 왕복 1회)

원주(단계2)는 이 범위가 아니다. v13d의 `orbit_capture_ros.py`는 쓰지 않는다. 원주는 v13e와 단계2 영수증이 승인된 뒤에 한다.

## 0. 전원
- 평지에 두고 팔 주변(뒤쪽 포함)을 비운다. 전원을 켜면 팔 토크가 켜진다(F1). 접힌 자세 그대로 받쳐진 상태를 지켜본다.

## 1. overlay v2 빌드 (PC에서 실행, 빌드는 Pi에서 돈다. launch 없음)
```bash
ssh pa23@pa23.local 'test ! -e ~/p3_capture_overlay_v2 && mkdir ~/p3_capture_overlay_v2 && echo new'
```
```bash
scp -r ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v2/src ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v2/pi/p0p4_overlay_build_v3.sh pa23@pa23.local:~/p3_capture_overlay_v2/
```
```bash
ssh pa23@pa23.local 'bash ~/p3_capture_overlay_v2/p0p4_overlay_build_v3.sh'
```
```bash
scp pa23@pa23.local:~/p3_capture_overlay_v2/p0p4_v3.log ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v2/pi_p0p4_v3.log
```
통과 기준: P1 OK, src SHA PC와 일치, `not found` 0, dynamixel_sdk·hardware_interface 경로가 원본과 같음. 실패하면 고치지 말고 로그만 보고.

## 2. v13d 복사 (새 폴더, state 파일 없어야 함)
```bash
ssh pa23@pa23.local 'test ! -e ~/p3_capture_release_v13d && mkdir ~/p3_capture_release_v13d && echo new'
```
```bash
scp ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13d/* pa23@pa23.local:~/p3_capture_release_v13d/
```
```bash
ssh pa23@pa23.local 'cd ~/p3_capture_release_v13d && sha256sum -c SHA256SUMS --quiet && echo SUMS_OK && python3 -B r6_pose_operator.py verify && test ! -e reports/capture_move_state.json && echo STATE_NONE'
```

## 3. 펴기 → 확인 → 접기 (Pi 터미널, 다른 OpenCR 사용자 없음)
```bash
ssh pa23@pa23.local
```
```bash
cd ~/p3_capture_release_v13d && readlink -f /dev/opencr && readlink -f /dev/ttyACM0
```
```bash
python3 -B r6_capture_move.py inspect --kind unfold --plan move_plan_unfold_B.json --plan-sha256 15c6a3f6fe76c33f4e1455803f741864b37bfafb2c03f2ed9fcd6414090bf71f
```
```bash
python3 -B r6_capture_move.py execute --kind unfold --plan move_plan_unfold_B.json --plan-sha256 15c6a3f6fe76c33f4e1455803f741864b37bfafb2c03f2ed9fcd6414090bf71f
```
- 펴진 뒤 j1이 왼쪽으로 도는 동안 **팔과 라이다 사이 간격을 눈으로 한 번 보고** 알려 준다(사진 불필요).
```bash
python3 -B r6_capture_move.py execute --kind fold --plan move_plan_fold_B.json --plan-sha256 d36ae6d19097e3573d5f4eaccba6e1b598ce955d7d41344081337f757f8518ab
```
- 전원은 fold가 `folded_on_support`로 끝난 뒤에만 끈다.
- unfold가 hold로 끝나면 fold를 포함해 다른 것은 하지 않는다. 전원·토크를 끄지 말고 출력만 보내 준다.

## 4. 결과 가져오기
```bash
scp -r pa23@pa23.local:~/p3_capture_release_v13d/reports ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13d_stage1_reports
```
보고 항목: 전류 최대, 도착 시간, 이벤트, state 파일, 라이다 간격 육안 1회.
