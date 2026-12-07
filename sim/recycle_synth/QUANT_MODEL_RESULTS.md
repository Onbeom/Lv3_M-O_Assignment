# SmolVLM FP16/int8 train3 진단 결과

완료승인 Lv3 `01a237ad-0a41-7953-be36-271c40695b16`.
artifacts/quantization_v1/model_probe1의 고정 train3/두 자식 exit0·종료,
동일prompt/inputtensorSHA/FP16기준캐시maxabs0 확인. 실제int8 Linear모듈297개.

| 측정 | FP16 | int8 |
|---|---:|---:|
| Torch peak allocated | 912.02 MiB | 536.27 MiB |
| Torch peak reserved | 924 MiB | 608 MiB |
| forward+CPU특징복사 중앙값(3회) | 17.70 ms | 77.49 ms |
| parameter bytes(버퍼제외) | 920,347,008 | 509,043,072 |

약375.75MiB allocator peak절감(41.2%)과 약4.38배 지연이 관측됐다.
모델전체/LLM·STT동시부하의VRAM이나실물end-to-end시간이아니다.
특징 cosine .9950/.9909/.9917, relativeL2 .0996/.1355/.1287.
고정ridge3trainargmax일치는학습점진단일뿐정확도/VLAΔhead호환증거가아니다.
새val평가·학습·운영교체없음. 지금은단순int8교체를채택하지않는다.
8GB절감다음후보는필요할때만VLM상주/호출·LLM문맥·STT CPU 유지와전용소형분류기이며,
각후보한국어JSON/취소/질문/모르는물체거절·지연을동일기준으로검증해야한다.
추가모델/의존다운로드승인은현재없다. 캐시모델범위로후속계획부터진행한다.
