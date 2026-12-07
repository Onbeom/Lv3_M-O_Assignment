# BNB 커널 최소 확인 계획 — 실행 승인 대기

분리 설치 완료 승인: Lv3 `01a23798-6ce0-7492-a17b-5162e8a19523`.
기존 환경을 변경하지 않고 프로젝트 전용 target를 PYTHONPATH로 지정하는 별도 자식 프로세스만 사용한다.
새 다운로드·설치·모델 적재·학습·ROS·Pi 작업은 없다.

`quant_kernel_probe.py`: 기존 검증된 GPU 신원 관문, RustDesk 정확 신원 예외(256MiB 이하),
free>=2048MiB, 그 외 compute process면 import 전에 중단한다.
설치 manifest complete·before=after·두 배포판 버전·실제 import 경로를 검사한다.
Torch/BNB/accelerate import 뒤 seed20261203, FP16 x8×128/weight64×128, bias없음,
Linear8bitLt threshold6/has_fp16_weights=False 한 모듈만 GPU에 올린다.
비교 기준은 동일 weight FP16 F.linear. warmup1+측정1, 실제 int8 weight,
출력 finite/동일shape/relativeL2<=.05를 통과 조건으로 고정한다.
버전/device/capability/오차/따뜻한 지연/torch peak allocator 및 GPU 전후 관측을 저장한다.
작은 커널 통과는 HF5.10 SmolVLM 통합 호환성·정확도·절감률의 증거가 아니다.

로그는 artifacts/quantization_v1/kernel_probe1.log, 새 결과 폴더 kernel_probe1.
실행 감독은 subprocess.Popen exact PID + 120초 communicate timeout; 초과 시 그 자식만
terminate→5초 후 kill, stderr/stdout/exit/감독 상태를 별도 기록한다. 신호 처리 native 호출 지연도
감독이 끝내며, 실패 시 자동 재시도/버전 변경/환경 교체/추가 의존 설치하지 않는다.
같은 GPU의 렌더·추론·학습을 시작하지 않는다. 기존 사용자 프로세스를 종료하지 않는다.

후속은 별도 완성 계획 검토 후: 캐시 SmolVLM 고정 train3만 FP16/int8 각각 별도 자식에서
같은 seed/prompt/processor/bs1/noKV/last960, 실제 변환 모듈 목록·loading keys·memory·warm latency·
특징 cosine/L2·기존 고정 ridge 점수/라벨 일치 비교. val33·학습·정책 교체 없음.
