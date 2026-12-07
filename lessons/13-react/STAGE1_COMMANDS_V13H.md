# 단계1 복구 명령 v13h (Lv3 L3-18 승인)

- 대상: v13d unfold 정지 상태(토크 ON, goal [2558,693,3519,2510])에서 펴기를 마치고 다시 접는다.
- 새 계획 q3_pre80_q4: unfold ed960c33…, fold 56fd10a6…
- 묶음: `artifacts/pi_capture_release_v13h`
  - SHA256SUMS 1013c969…
  - manifest 9c635821…
  - operation_approval 699fb9e1…(L3-18)
- 원주(단계2)는 이 범위가 아니다.

## 받아들인 예외 (L3-18)
- 예외 범위: unfold 표본 2~7(j3가 올라가는 중이고 j4는 접힌 그대로)에서, 승인된 라이다 3쌍(link5·gripper_left·gripper_right)만.
- 모형에서는 처짐 ±6일 때 이 쌍이 라이다에 닿는다. 실물은 read6에서 닿지 않았다.
- 그래서 사용자가 처음 약 20 s와 j1 회전 시작을 지켜본다. 닿을 기미가 보이면 **Ctrl+C**를 누른다.
  - Ctrl+C를 누르면 goal=present로 그 자리에 선다. 토크는 끄지 않는다.

## 1. 복사·검증 (PC 터미널)
```bash
ssh pa23@pa23.local 'test ! -e ~/p3_capture_release_v13h && mkdir ~/p3_capture_release_v13h && echo new'
```
```bash
scp ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13h/* pa23@pa23.local:~/p3_capture_release_v13h/
```
```bash
ssh pa23@pa23.local 'cd ~/p3_capture_release_v13h && sha256sum -c SHA256SUMS --quiet && echo SUMS_OK && diff <( (cut -c67- SHA256SUMS; printf "SHA256SUMS\nCHECKS.json\nmanifest.json\noperation_approval.json\n") | sort) <(ls -A | sort) && echo NO_EXTRA && python3 -B r6_pose_operator.py verify && test ! -e reports && echo STATE_NONE'
```

## 2. v13d state 파일 복사 (원본은 그대로)
```bash
ssh pa23@pa23.local 'mkdir ~/p3_capture_release_v13h/reports && cp -p ~/p3_capture_release_v13d/reports/capture_move_state.json ~/p3_capture_release_v13h/reports/ && cmp ~/p3_capture_release_v13d/reports/capture_move_state.json ~/p3_capture_release_v13h/reports/capture_move_state.json && echo STATE_SAME && sha256sum ~/p3_capture_release_v13d/reports/capture_move_state.json ~/p3_capture_release_v13h/reports/capture_move_state.json'
```

## 3~6. Pi 터미널 (다른 OpenCR 사용자 없음)
```bash
cd ~/p3_capture_release_v13h && readlink -f /dev/opencr && readlink -f /dev/ttyACM0
```
```bash
python3 -B r6_capture_move.py inspect --kind unfold --plan move_plan_unfold_B.json --plan-sha256 ed960c330a1baf00e883c7a490df46d21c1a4fed8e04103d59dd301b23d5bd2d
```
```bash
python3 -B r6_capture_move.py execute --kind unfold --plan move_plan_unfold_B.json --plan-sha256 ed960c330a1baf00e883c7a490df46d21c1a4fed8e04103d59dd301b23d5bd2d
```
- `MOVE`를 입력한다.
- 처음 약 20 s와 j1(맨 아래 관절)이 돌기 시작할 때를 지켜본다. 닿을 기미가 보이면 Ctrl+C.
- 약 1분 걸린다. 끝나면 B 자세에서 라이다 간격을 눈으로 한 번 보고 알려 준다.

```bash
python3 -B r6_capture_move.py execute --kind fold --plan move_plan_fold_B.json --plan-sha256 56fd10a61fee0f140cacc4c60c7bfc4a70265768ef597ede5e7ccc32d1052711
```
- unfold가 `capture_pose_reached`일 때만 실행한다.
- hold나 stop이 나면 재시도하지 않는다. 전원·토크를 끄지 않고 출력만 보내 준다.
- 전원은 fold가 `folded_on_support`로 끝난 뒤에만 끈다.

## 7. 결과 가져오기 (PC)
```bash
scp -r pa23@pa23.local:~/p3_capture_release_v13h/reports ~/waffle-mpx-lyrical/artifacts/pi_capture_release_v13h_stage1_reports
```
