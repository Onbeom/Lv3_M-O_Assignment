# R6 좌표계 감사·분리 설계 (2026-12-03, 적용 전 검토)

## 확인된 근거와 아직 확인할 것

STATUS 531/557~560의 실물 사진 기록: 모터 joint1≈0.70에서 실물 정면, joint3는 모터값−약0.70이 실제 기구각. 이후 영점 확인 사진과 set_zero 저장이 완료되었다. 현재 파일은 front=.7563, offsets=[.0245,.6243,.0276]. 이 저장값을 임의 변경하거나 재영점이 필요하다고 단정하지 않는다.

현재 RSP는 하드웨어 `/joint_states`의 모터각을 그대로 사용하며 기존 FK/IK는 offsets를 빼 기구각을 사용한다. 이 두 계산이 같은 기구를 나타낸다는 증거가 없다. 앞선 `R6 raw URDF` 한계 표현과 raw FK는 이 감사로 재검증 대상으로 표시한다. 기존 v4의 실측profile 관문이 거짓이므로 실제 주행에는 사용하지 않았다.

## 제안 계약

| 값 | 의미 | 보정 |
|---|---|---|
| raw motor | SDK tick→rad, 컨트롤러/원본 joint_states 피드백 | 변경 없음 |
| logical/URDF joint | 실제 기구학 관절각 | raw − 검증된 saved offsets |
| arm_task value | 현재 API의 논리 목표 | executor에서 +offsets 하여 모터 목표 |
| RSP 입력 | 기구각으로 변환한 별도 joint_states_urdf | 원본 토픽·하드웨어 피드백은 유지 |
| FK/카메라 nominal pose | URDF/기구각 | raw 스냅샷을 같은 offsets로 변환한 뒤 FK |
| R6 기구한계 | URDF의 joint geometry limit | logical에서 평가(로컬 v6, 완성 검토 중) |
| 모터 전기적 범위 | firmware tick 0..4096→±π | 기구한계와 별도로 검사, 실제 설정 대조 필요 |

새 node/guard가 적용되기 전에는 위 의미를 단정해 실제 모터를 움직이지 않는다. 값의 frame/profile version을 status·촬영metadata·실측profile에 명시해 구형/신형 혼용을 막는다. offsets를 bodyTF와 목표에 두 번 더하거나 빼지 않는다. gripper와 바퀴의 위치·속도는 이 4관절 offset 변환을 적용하지 않는다.

마지막 관측 raw [.75472,-.97254,1.34837,.33287]와 저장값을 뺀 기구각은 약 [-.00158,-.99704,.72407,.30527]. 이 해석에서도 j3 및 여유 j4 상한을 넘으므로, 변환 도입 자체가 현재 자세의 안전 인증이나 자동 회복 허가가 되지는 않는다.

필요 시험: 변환 왕복/1회만 보정/비유한·missing offsets·stale 차단, raw motor와 logical 한계의 독립 거절, 기존 savedpose semantics/ready·reach yaw 유지, RSP 전용중계의 원본 무변경, URDF FK/TF 수치 일치, Pi/protocol frame mismatch 거절. 기존 보정값은 보존한다.

실제 펌웨어 물리 hardlimit를 ±π라고 인증하지 않는다. ±π는 SDK tick 변환 정의이며 software motor envelope/command min-max는 보수적인 명령 범위다. 상태 PROFILE=r6-logical-v2/limits_frame=logical_urdf/joint_state_frame=raw_motor로 구형 schema를 거절한다. overlay3는 joint geometry limits를 유지하고 ros2_control command_interface의 raw min/max만 offsets를 더해 교집합으로 생성한다. hardware R6에서 offsets UNSET/지원 누락은 Node 생성 전에 실패한다.
