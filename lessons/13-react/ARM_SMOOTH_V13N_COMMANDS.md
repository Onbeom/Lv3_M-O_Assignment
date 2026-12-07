# v13n 펴기 실물 명령 (ARM-SMOOTH A, Lv3 승인 2026-12-07)
> **보류(12-07 10:36 Codex 회신): 실행 금지.** Codex가 A-R2(첫 j3 확인만으로 다른 관절 큰 lead 허용·과속 놓침)·A-R3(bias 더한 실제 목표가 lead·run 끝 제한 밖)를 지적했다. 영수증은 `operation_approval.suspended_codex_20261207.json`으로 바꿔 두어 도구가 실행을 거부한다. 수정·Codex 재검토·Lv3 재판단 뒤 새 명령서를 쓴다.
> **12-07 0-EK:** 수정본은 v13o(`artifacts/pi_capture_release_v13o`, 영수증 초안만). v13o 명령서는 Lv3 확인·Codex 재검토·영수증 설치 뒤 새로 쓴다. 그때까지 실물 펴기는 v13m step만.


조건: 사용자 "로봇 사용 가능", 배터리 충분, bringup·다른 직렬 사용자 없음, 팔 옆에서 보며 Ctrl+C 가능.
영수증: `operation_approval.json` 4f72540f (manifest 00a951a3, review_turn "Lv3 ARM-SMOOTH 조건 확인 2026-12-07").
16/6은 이 결과 보고 뒤 따로 요청한다. 접기는 8/3 step 방식만 허용된다.

## 1. PC 터미널: Pi로 복사 (한 번)
```bash
ssh pa23@pa23.local 'mkdir -p ~/p3_capture_release_v13n'
```
```bash
scp ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13n/* pa23@pa23.local:~/p3_capture_release_v13n/
```

## 2. Pi 터미널: 무결성 확인
```bash
cd ~/p3_capture_release_v13n && sha256sum -c --quiet SHA256SUMS && sha256sum operation_approval.json manifest.json | cut -c1-8
```
- 기대값: `4f72540f operation_approval.json`, `00a951a3 manifest.json`. 다르면 멈춘다.

## 3. Pi 터미널: 펴기 (12/5, 연속 이동)
```bash
~/p3_capture_release_v13n/unfold_v13n.sh 12/5
```
- 확인 문구가 나오면 `MOVE`를 입력한다.
- 처음에 Drive Mode 확인(8/3, +60 tick)을 한다. 통과하지 못하면 hold하고 끝난다. 이것은 정상 거부다. 로그를 보고하면 된다.
- 이상하면 Ctrl+C를 누른다. 그 자리에서 hold하고 토크는 ON으로 유지된다. 전원·토크를 끄지 않는다.
- 로그: `~/p3_capture_release_v13n/reports/unfold_v13n_*.log`. 시간, 구간별 최대 전류, 배터리 전압, hold 여부를 보고한다.

## 4. 접기 (필요할 때, 8/3 step)
```bash
cd ~/p3_capture_release_v13n && source ~/p3_capture_runtime_v13l/capture_env.bash && python3 -u -B r6_capture_move.py execute --kind fold --plan move_plan_fold_B.json --plan-sha256 8b762293b6f9091001eb89845990b4178f2230b5ee78babc1163546b2f19b49e --operator-watch
```
