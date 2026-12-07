# 현재 작업과 실물 상태 — 2026-12-07

목표: 텍스트→LLM→물품/로봇 위치→Nav2→실물 집기 시연. 사용자가 19시 전후 시연까지40분 확보. 새테스트코드만 수정허용, 기존실사용/launch/영점/한계/SDK/원주데이터 불변. 아직 실물 이동·팔구동을 실행하지 않았다.

Pi 현재 사용자 직접ON, IP10.2.150.147, boot7407dcf6-9325-43ff-85cd-0d0c07623af9, 접힘받침안정은사용자보고. launch0. 기존부팅자동토크ON가능성은보존, 무구동부팅으로표시하지않는다. SDK/read외 목표/토크/heartbeat/profile쓰기를하지않음. 처음snapshot은SDK경로미설정으로장치열기전실패했지만기존budget1소진그대로보존. import-only v1의symlink비교오거부도보존. v2가실제4모듈SHA통과했고 Check별도승인후새once원장으로물리READ1회만수행했다. new_physical_read_result.json: 75reads/0writes/cleanup없음, battery12.08~12.09V, lastticks[3212,707,3532,2511], grip2409, peakcurrent[2.7,0,0,0]mA, firmware진행/mailbox_alive. 이는goal동기화/부하중안전인증이아님. 새once와기존budget을절대로삭제/초기화하지않는다.

검토: 사용자지정체크01a24e27-424b-7e71-93cb-6ad6b66cd9a9 local. OWNER25잔여해소, LIVE L1~3 local24잔여해소. actualbridge/launch/펴기/집기허가는아님. 모든회신원문 OWNER_REVIEW_RESPONSE/LIVE_REVIEW_RESPONSE. BASE_BRIDGE_REVIEW_REQUEST 실제후보검토대기, 실행permit없음. SIM_VIEW 3파일검토대기. 실제도구호출각승인/실패/새범위는OWNER에따른다. 메시지권한사용자명시.

추가코드: localmap finiteonlyunknown보존/save→설치Nav2loader3회귀, actualstatus생산자callback START wrapper(실제executor라원래PiArm과병행금지), Pi challenge응답과RTT기반신선도, fixedarmgate12와basebridge4순수대역통과. 새BASE후보는ROS통합/실물미시험이며아직미완성이다. 새Pi launch도미배포이며존재하지않는runtime helper import등검토필요. actuator command를직접실행하지말것.

진행중: study_current_unfold_test.py CPU/FCL, 로그 current_unfold_study.log, 결과 current_unfold_study/study.json. 실제v13m from_present 현재start의명목중심경로만, 실제그리퍼/보상/케이블/지원/FCL연속인증없으므로execution_allowed=false. 퇴역read3/R6한계변경으로우회하지않음.

발표보조: SIMULATION_REPLAY_NOT_PHYSICAL.mp4는기존실제LLM5.01s+실제Nav2모의3.13m+.43m로그의30초재생, 실물/팔없음문구항상표시. original runs/20261207-144004_231e7f82. 물품인식/집기ACK는합성이고실제VLA가아님. 새interactive simulation은같은Supervisor77/78만·RViz/Marker로화면추가, 검토뒤실행해야함.

다음: FCL결과·새READ결과검토→구체실제시작/단일펴기승인없으면실행보류. BASE실패경로·독점/부팅·wholearm실측·scoped Nav2 실제연결검증 필요. 실물인식/정밀접근/집기전이와wholearm궤적은여전히미완료. 시간때문에준비됐다고표시하지않는다. 로봇상태가바뀌거나사용자가이상보고하면운영하지말고현재상태를기록한다.
