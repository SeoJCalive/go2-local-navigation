# G04-K 사전 등록: ideal-base Nav2 계층 판정

## 목적과 불변 실행 조건

목적은 **Nav2 navigation through narrow passages with an ideal base; does NOT claim Go2 locomotion**이다. SIM-ONLY / Nav2 layer test이며 실제 로봇을 사용하지 않는다. 이 문서는 kinematic 구현과 자기 검증, G04-K 실행 전에 독립 commit한다. 기존 G04 v1~v3의 0/3 FAIL 기록을 보존한다.

- 기준 main: `37d8a18fc2e654ece1638cc0f65f22c5ff4fd27b` 및 그 뒤 STEP 1 안전 정지·계측 분리 merge. STEP 1은 Nav2와 policy를 변경하지 않는다.
- main과 다른 Nav2/DWB·planner·checker·critics·radius·inflation·recovery 파라미터: **없음**. `nav2_mujoco.yaml`·관련 launch와 실제 parameter dump를 보존한다. min_vel_x는 main의 `0.0`이다.
- simulator 차이 전부: 명시 opt-in `base_mode=kinematic`, 고정 stand 관절·높이, freejoint SE(2) 적분, locomotion joystick shaping 해제. 기본은 `rl`이다.
- 명령은 같은 Twist→bridge→watchdog→FIFO를 사용한다. vx/vy/wz의 bridge 양자화를 기록하고 같은 MuJoCo model·LiDAR·odometry/TF·GT·contacts·clearance·ownership instrument를 유지한다. Nav2 입력이나 센서 관측값을 주행 정답으로 바꾸지 않는다.
- 벽 nonfloor 접촉은 같은 contact 계측으로 남기고 첫 penetration에서 운동학 이동을 정지시킨다. 접촉을 무시한 통과를 허용하지 않는다.
- 매 세션 native의 실제 `SIM-ONLY / Nav2 layer test` 및 `base_mode=kinematic active` 로그·설정 receipt가 필수 gate다. 설정 문자열만으로 active를 증명하지 않는다.
- frozen map은 G03 H3, world→map은 yaw=6.918148519170386e-05, tx=-0.0014251051562314404, ty=4.5958254625307515e-05다. 매회 같은 고정 변환을 쓰며 AMCL로 재적합하지 않는다.

## G04 이전 fresh-session 자기 검증과 STOP

각 명령 시험은 G04와 분리된 새 simulator/controller/bridge 세션에서 수행한다. 기립 후 ideal mode를 활성화하고 실제 command path로 8 sim s 유지한 마지막 4 s GT를 측정한다. 아래 명령·문턱은 결과를 보기 전에 동결한다.

| 시험 | bridge Twist (vx,vy,wz) | 요구 |
| --- | --- | --- |
| 전진 4개 | (.05,0,0),(.10,0,0),(.20,0,0),(.30,0,0) | 각 정상 vx 상대 오차 <5% |
| yaw 4개 | (0,0,.05),(0,0,.10),(0,0,.20),(0,0,.40) | 각 정상 wz 상대 오차 <5% |
| combined arc | (.10,.05,.20) | body vx/vy/wz 각각 상대 오차 <5% |
| 영명령 | 각 시험 뒤 (0,0,0), 8 sim s | XY drift ≤1 mm, yaw drift ≤1 mrad |
| 강제 벽 접근 | (0,.20,0), 최대 20 sim s | nonfloor contact 또는 clearance<.10 계측과 안전 정지 receipt |

8초를 유지하지 못한 표본·누락·비유한 값은 FAIL이다. 각 velocity 시험의 odom은 동일 시각 GT에 보간해 XY/yaw drift를 보고한다. odom→base TF는 같은 stamp odom pose와 XY 1 mm/yaw 1 mrad 이내, GT 대비 odom 최종 drift는 XY .02 m/yaw .02 rad 이내여야 한다. LiDAR는 frame·증가하는 sim stamp·nonempty finite point count를 확인하고 world model의 고정 벽에 대한 cloud 일관성 오차를 보고한다. static lidar transform과 native ray geometry를 그대로 쓰고, TF 조회 실패·정지 중 데이터 중단은 instrument FAIL이다.

자기 검증 하나라도 FAIL이면 **즉시 STOP, G04-K 0회, 병합 없음**으로 보고한다. 계측 수정이나 tuning 후 같은 표본을 대체하지 않는다. 자기 검증 PASS receipt·exact implementation HEAD·PR CI success가 모두 있어야 G04-K를 시작한다.

## 동결 목표 42개

v2/v3의 좌표·yaw·순서를 그대로 쓴다. 양성 34, 음성 4, 경계 4다. PI는 수학적 π다. map 목표는 위 고정 변환으로 계산한다.

| ID | 종류 | world (x,y,yaw) | 통로 |
| --- | --- | --- | --- |
| C01 | positive | (0.8,0,0) | 접근/복귀 |
| C02 | positive | (1.5,-1,0) | 접근/복귀 |
| C03 | positive | (0,0,0) | 접근/복귀 |
| S01 | positive | (-4.2,0,-PI/2) | P14 |
| S02 | positive | (-4.75,-1.6,-PI/2) | 접근/복귀 |
| S03 | positive | (-4.75,-3.1,PI) | P01 |
| S04 | positive | (-6.7,-3.15,-PI/2) | P03 |
| S05 | positive | (-6.713933569,-5.184581478,0) | P05 |
| S06 | positive | (-4.013933535,-5.184768268,PI/2) | P02 |
| S07 | positive | (-3.913819384,-3.534775166,PI/2) | 접근/복귀 |
| S08 | positive | (-3.913791712,-3.134775161,0) | P04 |
| S09 | positive | (-2.413791693,-3.134878933,0) | P06 |
| S10 | positive | (1.5,-3.1,PI/2) | 접근/복귀 |
| S11 | positive | (1.5,-1.7,PI) | P13 |
| S12 | positive | (0,0,0) | 접근/복귀 |
| E01 | positive | (0.536547333,1.764917043,0) | 접근/복귀 |
| E02 | positive | (2.436540439,1.664785597,-PI/2) | P26 |
| E03 | positive | (2.445,0.25,0) | P27 |
| E04 | positive | (4.2,0,0) | P17 |
| E05 | positive | (5.186395192,-0.435404679,0) | 접근/복귀 |
| E06 | positive | (7.1,-0.38,-PI/2) | P38 |
| E07 | positive | (7.086312198,-1.635536139,PI/2) | P29 |
| E08 | positive | (7.04,1.6,PI/2) | P30 |
| E09 | positive | (4.2,0,PI) | 접근/복귀 |
| E10 | positive | (0,0,0) | 접근/복귀 |
| N01 | positive | (-0.2,1.7,PI/2) | 접근/복귀 |
| N02 | positive | (-0.2,3.2,PI) | P11 |
| N03 | positive | (-2.5,3.9,PI) | 접근/복귀 |
| N04 | positive | (-3.813314358,3.765218007,0) | P15 |
| N05 | positive | (0,0,0) | 접근/복귀 |
| X01 | negative | (-3.2,-2.27,0) | P07 |
| R01 | positive | (0,0,0) | 접근/복귀 |
| X02 | negative | (-6.2,2.65,0) | P08 |
| R02 | positive | (0,0,0) | 접근/복귀 |
| X03 | negative | (-6.2,3.85,0) | P09 |
| R03 | positive | (0,0,0) | 접근/복귀 |
| X04 | negative | (5.9,2.08,0) | P10 |
| R04 | positive | (0,0,0) | 접근/복귀 |
| B01 | boundary | (5.286315634,-1.585411611,0) | 접근/복귀 |
| B02 | boundary | (7.036312197,-1.63553268,0) | P28 |
| B03 | boundary | (3.786696114,3.91469223,0) | 접근/복귀 |
| B04 | boundary | (5.1,2.93,0) | P25 |

## 통로 판정

다음 world 단면의 내부를 계획 path와 독립 GT base 궤적이 모두 횡단해야 한다.
단면 선분 양쪽의 궤적 표본을 연결한 segment와의 교차를 계산하고 endpoint
접촉만으로는 통과로 세지 않는다. 계획은 각 발행 path 내부에서만 검사한다.
GT는 전체 비경계 navigation 구간에서 검사한다. SW 순서는
P14→P01→P03→P05→P02→P04→P06→P13이며 각 통로의 첫 횡단 순서를 적용한다.
나머지 양성 통로도 각각 횡단해야 한다. 도달만으로 통과를 주장하지 않는다.

| 통로 | 단면 endpoints world |
| --- | --- |
| P14 | (-3.2,-.8),(-3.2,.8) |
| P01 | (-5.4,-2.4),(-4.1,-2.4) |
| P03 | (-5.4,-3.83),(-5.4,-2.46) |
| P05 | (-7.9,-4.25),(-5.85,-4.25) |
| P02 | (-5.2,-5.9),(-5.2,-4.67) |
| P04 | (-4.55,-4.1),(-3.26,-4.1) |
| P06 | (-3.2,-3.5),(-3.2,-2.46) |
| P13 | (.8,-2.4),(2.2,-2.4) |
| P26 | (1.45,1.35),(1.45,2.34) |
| P27 | (1.75,1.05),(3.14,1.05) |
| P17 | (3.2,-.8),(3.2,.8) |
| P38 | (6.196232279723005,-.9400273008873541),(6.18,.18) |
| P29 | (6.46,-1.2),(7.9,-1.2) |
| P30 | (6.18,1),(7.9,1) |
| P11 | (-1.2,2.4),(.8,2.4) |
| P15 | (-3.2,3.3),(-3.2,4.5) |
| P07 | (-3.2,-2.34),(-3.2,-2.2) |
| P08 | (-6.2,2.46),(-6.2,2.84) |
| P09 | (-6.2,3.56),(-6.2,4.14) |
| P10 | (5.9,1.82),(5.9,2.34) |
| P28 | (6.2,-2.34),(6.2,-1.46) |
| P25 | (4.5,2.46),(4.5,3.4) |

X01~X04는 각각 해당 목 중점으로 실제 NavigateToPose를 보낸다. 네 건 모두
전송부터 150 wall s 안에 ABORTED(6)여야 한다. SUCCEEDED·reject·cancel·timeout은
실패다. 해당 목표 구간에서 `/plan`의 nonempty path가 없어야 하며, local/global
costmap snapshot과 planner 실패 로그를 보존한다. 목표 `.1 m` tolerance 사각
안에 실제 global costmap의 통행 cell이 있으면 정적 모델 전제 불일치 FAIL이다.
GT base가 단면을 횡단하거나 단면에서 법선 거리 `.15 m` 이내·선분 접선
범위 내부로 들어가면 닫힌 틈 진입 FAIL이다. contact·clearance·fall도 적용한다.
각 음성 직후 R01~R04의 성공은 다음 목표 진행 가능성을 증명한다.

## 불변 기준과 경계 제외

양성 각 SUCCEEDED(4), terminal qpos XY 오차 ≤.30 m, 전송부터 terminal까지
≤150 wall s다. 150은 G03 유지이며 음성의 동일 예산은 본 거부 시험의 사전 설계
선택이다. boundary도 같은 관측 예산을 사용한다. 전체 세션 outer budget은
7,200 wall s이며 이는 42×150에 startup/종료 여유 900을 더한 운영 상한이다.

G03 v3의 나머지 기준은 그대로다. 기립은 z≥.22 m·|roll/pitch|≤15°의 연속
1 sim s 끝이 시작 후 10 sim s 이내여야 한다. 이후 z<.18 m 또는 각도>60°인
fall frame 0, 비바닥 contact 0, 매 physics step clearance≥.10 m다.
G03의 동일 native posture·clearance·contact 코드를 그대로 사용한다.
G03 문서에 명시한 값의 출처도 그대로이며 실물 안전 경계로 일반화하지 않는다.

경계는 마지막 B01 전송 시각부터 physics 종료까지 별도 구간이다.
해당 구간의 도달·시간·오차·통로 coverage·contact·clearance·fall·recovery
성능은 기록만 하고 G04 verdict에서 제외한다. B01 전까지의 전체 기립·주행
physics는 모두 본 판정에 포함한다. 경계 실패를 본 시험 실패로 바꾸지 않는다.
경계도 안전 한계 위반 시 즉시 종료하며 미수행 경계는 명시한다.

명령 primary 전수 귀속과 map→odom owner, 계측 완전성, 종료는 경계를 포함한
전체 세션에서 확인한다. RMW handle→DDS GUID→실제 graph node이며
dds_take를 유지한다. 미식별·외부 메시지/endpoint 0, fallback 0이다.
서로 다른 Nav2 GID의 [t,t+.25 wall s) 창 중첩 0이며 zero Twist도 포함한다.
map→odom은 AMCL 하나, lifecycle 여섯 FINALIZED, SIGKILL·TERM/KILL
escalation·owned residue·cleanup error 0과 기존 process identity 보존을 요구한다.
physics·GT·동시각 AMCL·path·action result/status·command·owner·parameter dump가
빠지거나 instrument failure가 있으면 FAIL이다.

Recovery는 현재 구성 spin/backup/wait를 허용한다. 실제 status의 UUID·active
시작/terminal·시간·sender GUID/node·횟수를 남기고 각 active recovery는 terminal
4/5/6으로 끝나야 한다. 주행 구간 recovery 미종료는 FAIL이다. 발신자 overlap이나
미식별을 recovery라는 이유로 면제하지 않는다. 미관측 행동은 coverage 미검증이다.



## FREE 배치·안전 정지

38개 양성/경계 목표는 실제 frozen global costmap의 cost 0 cell에 있어야 한다. inscribed(cost 99) 중심까지 거리에서 반 cell 대각선 .05/sqrt(2)를 뺀 보수적 margin ≥.20 m가 모두 성립해야 한다. X01~X04는 blocked 좌표를 유지한다. v2의 13개 수정 좌표가 위 표에 모두 반영돼 있으며 목표 재선정은 없다.

경보·일반 goal abort·종료 때 cancel-all을 먼저 요청하고 같은 bridge topic의 zero를 50 Hz 유지한다. GT .25 sim s 차분 선속도 <.03 m/s·각속도 <.10 rad/s가 연속 1 sim s 성립해야 teardown/resume한다. 최대 15 wall s이고 취소 응답·timeout 뒤 terminal은 각각 최대10 s 확인한다. cancel/terminal/표본 불완전은 instrument FAIL이다. 정지 GID는 실제 graph node로 귀속하며 정지 요청 후 6축 zero만 허용한다.

경보 첫 native frame(일반 종료는 stop request)부터 해당 정지 구간 끝까지 매 physics frame 최대 XY 이동 ≤.10 m, 최소 clearance ≥경보 시 clearance−.05 m, teardown 전 정지 확인이 모두 gate다. 경계에도 정지·귀속·계측·종료 gate를 적용한다. 본 구간 기존 clearance≥.10 m도 유지한다. delayed path는 callback 당시 goal이 아니라 생성 stamp의 goal/time window와 endpoint로 귀속하며 귀속 불명은 instrument FAIL이다.

## 실패·3회 판정·기록

NavFn/planner 실패마다 그 시각의 actual global costmap, start-cell/footprint cost, footprint·AMCL/map-base TF stamp와 로그를 보존한다. 이 진단 자체는 기록 전용이며 gate가 아니다. 일반 goal 실패는 재시도 없이 다음 동결 목표로 진행하고 FAIL을 보존한다. 안전 경보·취소 미완료·process/instrument 실패면 즉시 세션 종료한다.

동일 HEAD·설정으로 fresh simulator/controller/AMCL 세션을 **3회 순차** 실행한다. 앞 run FAIL도 뒤 fresh run의 기준을 바꾸지 않는다. 재시도·표본 교체·실행 사이 변경은 없다. 모든 적용 gate가 각 회 PASS이고 **3/3**이어야 최종 PASS다. **any instrument failure = FAIL**이다. PASS 때만 PR merge와 exact main CI success를 확인한다. FAIL은 병합하지 않고 진단만 하며 tuning하지 않는다.

증거는 `.omo/evidence/g04-narrow-passage-nav2/g04k/`에 보존한다. 소유자가 보는 `.omo/evidence/g04-narrow-passage-nav2/live/progress.log`에 한국어 줄을 정확히 **`G04-K 판정`**으로 시작해 자기 검증, run k/3 시작·끝, 목표별 시간/오차/clearance, recovery·경보·정지·teardown와 최종 판정을 기록한다. 각 단계 끝에는 짧은 `G04-K 단계` 줄을 추가한다.

