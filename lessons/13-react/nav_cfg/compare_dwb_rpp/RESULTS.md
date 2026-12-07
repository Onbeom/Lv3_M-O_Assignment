# RotationShim + RPP / DWB 초기 통합 구동 결과

2026-12-02. 실제 로봇과 독립된 rooms 모의세계의 **한 목표·한 회차씩**이다.
본 비교/튜닝/실물 시험이 아니다. 기본 RPP는 교체하지 않았다.
범위 승인 turn01a2367c-110a-7070-baad-acddc5e9fae5, 비ROS20시험 통과.

공통: native2cm의6×5m rooms, 문.9m, 출발(1,1,.3), 목표(4,2.05,0), AMCLseed23/잡음RNG0,
NavFn A*, 같은Shim/위치추정/센서/rect footprint/목표검사/속도.08m/s·.20rad/s,
controller10Hz/동일bridge/모의Pi실행기. 두YAML은primary_controller만다름(기본과seed설정은별도사본).
기존 지도생성기 축척문제를 새 native2cm 출력으로 피했고 과거시험과합산하지않는다.

| 지표 | RPP | DWB |
|---|---:|---:|
| 준비 ready | 5.877s | 5.806s |
| 관측 valid | true | true |
| Nav2 action | succeeded | succeeded |
| 전체 action 시간 | 42.742s | 45.042s |
| 첫 명령까지 | .604s | .606s |
| 실제 주행거리 | 3.151m | 3.166m |
| 누적 회전 절댓값 | .954rad | 2.367rad |
| 충돌 tick | 0 | 0 |
| 최종 실제 위치 오차 | .09593m | .06642m |
| 최종 실제 방향 오차 | .200197rad | .111315rad |
| 자체 성공(xy≤.12m/yaw≤.20rad/무충돌/유효) | **false** | **true** |
| 표본 최소 여유거리 | .24363m | .27388m |
| 명령 수신 간격 p95 / max | .100250 / .101029s | .100323 / .101040s |
| 명령 수신 간격 >200ms 비율 | 0 | 0 |
| missed-rate 경고 줄 수 | 0 | 0 |
| 실제 제어연산 시간 / 복구 횟수 | 미계측 / unknown | 미계측 / unknown |
| 정리 잔류 | 0 | 0 |

이번 RPP는 yaw기준을 약.000197rad 초과했다. 사후 허용오차를 바꾸거나 반올림해 성공으로 바꾸지 않는다.
DWB는 이 회차에서 기준을 통과했고, RPP보다 전체시간이 약2.30초 길고 누적회전이 더 컸다.
이 수치로 전반 성능 우위/평균성공률/연산부하를 확정하지 않는다.
동일seed도 wall-clockROS scheduling 때문에 완전히 동일한 센서 시계열을 보장하지 않는다.
수신간격은 controller 연산시간이 아니며 여유거리도 .1초 자세표본/cap.8m·팔미포함 한계가 있다.

## 산출물

- RPP: `artifacts/nav_compare/20261202T202057_rpp_1ae66544`
- DWB: `artifacts/nav_compare/20261202T202217_dwb_a9b8ba36`

각 폴더 manifest.json(명령·source/package SHA·격리설정), processes.json,
observer.json/preparation, truth.jsonl, metrics.json, mock/pi/nav/observer.log,
map/rooms.yaml·pgm·collision_grid.npy·map_validation.json, cleanup.json, run_result.json.
양쪽 plugin 생성 및 lifecycle4개active 확인. 양쪽root4개exit0/cleanup.remaining[]이고,
종료후 /proc에서해당실행token/domain 프로세스미관측 재확인. 실물domain23/Pi연결없음.
기본 nav2_lab_params.yaml SHA a2929e731abd0924c41962fa81e064d3ff28bfbb82ac34f9ac97bda79e599832 보존.

보존된 시행착오:
- `20261202T201323_rpp_7b51c4d6`: 초기pose전송이planner활성뒤여서준비실패,목표미시작/거리0,정리잔류0.
- `20261202T201634_rpp_296d9ff5`: 준비수정후action성공41.942s지만xy.1280m로자체실패.
  관측v1은첫명령지연.6048s를전체commandcoveragegap으로판정해validfalse.
  기존결과재산출/삭제안함. v2에서전체action시간·첫명령지연·활성제어창분리하고내부/끝gap검사는유지.

## 다음 단계

당장 기본설정 교체하지 않는다. 필요 시 별도승인후 PLAN의독립목표/여러seed와동일튜닝예산으로
실패유형·지연·경로·충돌·오차를반복평가한다. 오늘실물closed_layout/p3_A/B/C 정합세계·낮은물체·
팔/수거함현황과운반경로제약은이rooms시험이검증하지않았다.
8GB 경량화는 MODEL_MEMORY_REVIEW.md의읽기검토까지완료이며실험/설치/양자화는별도승인대상.
Pi복귀후우선실물경고계측/원인수정과R6·R1~R3배포/통합·TF/마스크/촬영으로진행한다.

최종 결과 공개·이번 한정 범위 종료 승인: Lv3 검토 turn `01a2367f-b2b8-7d11-a25f-5c208552fd71`. 원본 지표/문서/정리 기록 일치 확인. 승인 기록 갱신 추가 재검토 불필요. 추가 seed·튜닝·모델 실행·실물은 별도 검토 대상.
