# 제품 형상 보조 데이터 v3 — 먼저 12장 렌더 검토

사용자 치수 기반 draft2 메시를 재사용한다. 제조사 CAD/인쇄 외관/실제 손목 카메라를
재현했다는 뜻이 아니다. 제품 사진 확보 후 외관을 보완하는 단계는 실물테스트에 남는다.

product_scene_plan.py의 새 seed20261204, 180개 계획(train120/dev30/holdout30):
각 세 제품1개씩, 세 tape 구역에 무작위 순열·구역205mm 안 변형 후 AABB 전체가 들어가도록 배치,
세움/누움·yaw/roll 무작위·찌그러짐 variant. train0..27(원형0포함), dev28..33, holdout34..40
메시 분리. 동일 제품의 변형 분할일 뿐 독립 제품/실사 시험이 아니다. 범위 밖 변형은 clipping없이 거절한다.
현재180/180계획성공, render0. planner순수3시험 통과, v1/RNG/기존pilot변경없음.

별도 gen_product_scenes.py는 기존검토된gen_products 렌더/검사 경로에서 분리했다.
전체180개를 바로 만들지 않고 각split앞4개씩 고정12개만 시험한다.
장면마다 카메라가 한 tape구역 중심을 보고 거리.4~.9m/높이.18~.35m의 experimental 시점이다.
팔 도달·실제 TF·실측K·실제 맵벽/부하를 검증하지 않으므로 실물맵 모의가 아니다.
단색 불투명 제품/색 랜덤 바닥/조명400~1600, 평면만. 실제 인쇄·투명PET깊이결측·가림방해물 부족.

출력 RGB640×480/opticalZ uint16mm/mask1can2pet3pack/instancebbox/meshvariant/SE3K/sceneplanSHA,
주석에는 배치된3개 및 실제 보이는 마스크 픽셀·clipped·split을 구분한다.
focus제품100픽셀이상/화면잘림없음, 바닥Z0/물체AABB 비겹침,
마스크bbox/픽셀수/가시픽셀깊이/투영box(3px여유)를 검사한다.
다른제품은 시야밖일 수 있고 배치3개=가시3개로 추정하지 않는다.
meta training_eligible=false 유지, 완성검토 전 학습반영 없다.

후보명령(검토후 host require_escalated):
`/home/pa4/IsaacLab/.venv/bin/python tools/project3/run_synth_pilot.py`
기존 GPUguard/RustDesk정확신원/free>=2048/다른compute거부를 SimulationApp import전에 수행한다.
양자화/모델 자식 모두 종료 확인 후 시작, 렌더와학습병행없음.
새 artifacts/recycle_products_v3/pilot12/log/supervisor만, 기존결과덮어쓰기거절.
동일 검토된120초감독:그자식terminate/5초kill,PID/exit/timeout/정리로그. 실패면조건완화/재시도없음.
환경기존isaacsim6_venv만, 다운로드·새설치·ROS·Pi없음.
12장 QC/실제이미지검토/로그/child종료 완료재검토 뒤180생성 여부별도판정.

## 12장 완료 및 180장 보조 corpus 실행 제안

pilot12 QC완료/exit0/PID580004종료. 12장/36배치/28가시·비focus최소58px,
focus12개는모두잘림없음·최소1103px. 실제contact sheet 직접확인, 완료승인
Lv3 `01a237b1-2890-7263-8a87-b0e85c865d19`.

같은 고정계획·코드로 별도 supplement180을 만들도록 wrapper에 `--frames 180`만 추가했다.
기본12는유지하고기존출력존재시거부한다. 명령(새범위승인전실행금지):
`/home/pa4/IsaacLab/.venv/bin/python tools/project3/run_synth_pilot.py --frames 180`
동일GPU관문/120초감독/재시도없음/새폴더·로그·QC/학습미반영.
pilot12와전체180은일부동일planframe을포함하므로둘을합치지않는다. corpus는180만사용후보.
렌더후전체QC·분할variant비교·clip/가시성집계·고정상하위view직접검토→완성재검토.
plain shape supplement로만관리하고training_eligible=false를유지한다.
이것만으로세실제품의모델·정식완성학습자료·실물시점이끝났다고보고하지않는다.
