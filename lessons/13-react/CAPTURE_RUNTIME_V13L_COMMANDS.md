# 촬영 명령 — 2026-12-04 수정본

Pi `~/p3_capture_runtime_v13l`에 코드와 실제 ROI `85,62,88,206`의 프로파일을 함께 배포했다. 기존 v13i/v13k 명령과 혼용하지 않는다. 팔 이동·state 파일은 기존 v13k 그대로이며 이 폴더에는 팔 이동 도구가 없다.

1. **터미널 1 (Pi)**: 현재 측정 launch에서 Ctrl+C 한 번. 종료 뒤 실행:

```bash
bash ~/p3_capture_runtime_v13l/start_capture.sh
```

2. launch가 시작된 뒤 **터미널 2 (Pi)**:

```bash
bash ~/p3_capture_runtime_v13l/record_coke_standing.sh
```

터미널 3은 PC 뷰어다. 두 스크립트가 overlay 환경·프로파일 SHA·ROI를 자동으로 읽는다. 프로파일 생성과 scp를 다시 할 필요가 없다.

사용자 요청에 따라 현장 주변 비움의 사전 조건과 실행 중 라이다 근거리 정지를 operator_observed 모드에서 제거했다. 관절 한계·전류·통신/센서 freshness·대상 추적/깊이 이탈·Ctrl+C 정지는 유지한다. 기존 strict 프로파일은 종전 동작을 유지한다. 실제 원주 실행은 사용자가 한다.
