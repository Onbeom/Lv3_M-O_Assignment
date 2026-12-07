# run2 tag 단계 좌표 수정 기록 (Lv3 L3-34 N5, 2026-12-06)

## 무엇이 바뀌었나
- prereg 기록 스크립트 SHA: `c43a73c6…` (prereg.json `script_sha256`)
- 현재 스크립트 SHA: `fbfda0e2…` (`lessons/13-react/d5_drop_contract_v1.py`)
- 바뀐 함수: `_tag_job` 하나. `base_to_bin_T(st)`가 돌려주는 행렬은 base→bin인데, 수정 전에는 이것을 bin 좌표 점(태그 모서리·바닥 발자국)에 그대로 곱해 base 좌표로 쓰고 있었다(역방향). 수정 후 `Tb = base_to_bin_T(st)`, `Bb = inv(Tb)`로 bin→base는 `Bb`, 카메라 원점의 bin 좌표는 `Tb @ cam`으로 분리했다. 입사각 법선도 `Bb`로 돌린다.
- prereg 매개변수(PREREG dict)·후보 격자·판정 기준은 바뀌지 않았다. prereg SHA `d19e7ced…`는 수정 전후 같다(검증 폴더 prereg 출력 `d19e7ced3486`).

## 영향 범위
- 영향 있음: `d5/tag.json`(재계산), `path/`(tag 결과를 strict 변종에 씀, 재실행).
- 영향 없음: `m3/`(run1 복사, SOURCE.txt), `d5/ik.json`, `d5/fcl.json` — `_tag_job`을 호출하지 않는다. 아래 검증으로 확인.
- 수정 전 산출은 지우지 않고 `superseded/`에 보관: `tag_frame_bug.json`, `info_approach_tag_frame_bug/`, `path_aborted/`(중단한 path 실행).
- 발견 경위: 거리가 멀어질수록 입사각이 커지는 비물리적 경향(같은 정면 자세에서 뒤로 갈수록 태그를 더 비스듬히 봄) → 좌표 역변환 확인.

## path_prereg의 성격 (정직한 기록)
- `path/path_prereg.json`은 **fcl 결과가 나온 뒤 고정한 단계 규칙**이다. 순수한 사전 등록이 아니다.
  - fcl.json 기록 12:03:56, 수정 tag.json 12:05:32, path_prereg.json 12:05:33.
  - "모서리 전부 통과일 때만 넓은 psi/e 허용" 규칙 문장은 fcl 실행 중(fcl.json 생성 전)에 썼지만, `d5_drop_path_v1.py`는 12:04:42에 strict/no_tag 두 변종을 넣으려고 다시 고쳤으므로 파일 시각으로 그 순서를 증명할 수 없다.
  - `no_tag` 변종은 **버그 있는 tag 결과(모든 놓기 자세 실패)를 본 뒤** 추가했다. 정보용으로만 쓰고 가능 근거로 쓰지 않는다.
- 따라서 path 결과(strict 0, no_tag pet 도달)는 run3에서 사전 등록 순서를 지켜 다시 확인해야 근거가 된다.

## 검증 재계산 (`artifacts/d5_drop_contract_v1_run2_verify`)
현재 스크립트로 prereg→m3→ik→fcl을 새 폴더에서 다시 돌려 run2와 비교한다. 결과는 아래 §비교에 적는다.

## 비교
2026-12-06 12:35 완료. 시간·스크립트 SHA 필드를 뺀 나머지는 **전부 같다**(행·요약·모서리 포함).

| 파일 | run2 | verify | 다른 필드 |
|---|---|---|---|
| m3/envelopes_v2p.json | 7915d531 | e9f68212 | 실행 시간만 |
| m3/f4p.json · grasp_feasibility.json · k2p.json | 390d508d · d33be3f4 · b7a7a3c4 | 같은 SHA | 없음 |
| d5/ik.json | e61d8995 | 5988228f | script_sha256, elapsed_s |
| d5/fcl.json | aee9a46a | a687c72c | script_sha256, elapsed_s |

→ `_tag_job` 수정은 m3·ik·fcl 결과에 영향이 없다(run1에서 복사한 m3도 현재 스크립트 재계산과 같음).
