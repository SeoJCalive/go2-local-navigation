# G04 좁은 통로 Nav2 사전 등록

## v3 사전 등록 — SIM-ONLY policy·속도 하한·실패 진단

이 절과 아래 사후 정정을 **구현과 실행 전에 독립 commit**한다. v1
`83bcac8`의 FAIL/FAIL/FAIL과 v2 `f02678a`의 FAIL/FAIL/FAIL은 그대로 유지한다.
v2 구현 `d461b96`에 아래 세 변경만 적용한다.

- 계측: `028b379`의 concurrent truth CSV tail 부분 행 제거 수정을 사용한다.
- SIM-ONLY policy: FSM `Velocity_Down.policy_dir`로 `go2_moe_cts_flat_max4.5_71k`를 선택한다. ONNX SHA256은 `b5e346db6031a0f7d2eec70e6cfa6628a56548cf8a9c75aff90cc3e52bb58150`이다. 기존 full FSM·기립·Down 선택·launch·bridge 경로를 유지한다.
- SIM-ONLY DWB: `FollowPath.min_vel_x`를 v2 `.15`에서 `0.0`으로 되돌린다. 근거는 아래 Path A에서 71k가 `.10~.15` 명령에 실효 이동한 관측이다. 최대 속도·checker·critics·bridge 배율은 바꾸지 않는다.

v2의 42개 목표 좌표·yaw·순서, FREE 배치와 margin, 음성 거부, 안전 정지와
post-alert 이동·clearance 기준, 모든 수치 문턱과 경계 제외를 그대로 적용한다.
71k의 약한 yaw 응답은 알려진 위험이다. Path A `.30` 명령의 실제
`.042423~.056678`, `.40` 명령의 `.111605~.204289 rad/s`를 기록하며 성공을
보장하지 않는다. `.083333`의 새 Path A 응답은 미측정이다.

계측 전제는 정규 acceptance 경로에서 실행 중인 FSM이 로드한 **실제 policy
디렉터리의 로그 증거**다. 실행 전 native·colcon build, 관련 tests,
instrument self-test와 exact-head PR CI가 모두 green이어야 한다.

NavFn/planner 실패가 발생할 때마다 실패 시각의 start-cell cost와 footprint
cost를 진단 자료로 남긴다. 실제 global costmap·AMCL pose·footprint 형상·
표본 시각·비용값을 보존한다. 이 추가 진단은 **기록 전용, verdict gate 아님**이다.

증거는 `.omo/evidence/g04-narrow-passage-nav2/v3/`의 새 세션 3개를 순차
실행해 보존한다. 기존 `live/progress.log`에는 한국어 **`G04/v3 판정`**으로
시작하는 줄을 쓴다. 재시도·표본 교체·실행 사이 설정 변경은 없다.
각 세션의 모든 적용 기준 PASS이며 **3/3**일 때만 전체 PASS다.
instrument failure는 언제나 FAIL이다. PASS일 때만 PR #8을 병합하고
main CI·merge hash를 확인한다. FAIL이면 병합하지 않고 증거만으로 진단한다.

## 2026-11-28 Path A 선택 규칙의 사후 정정

원래 Path A 사전 규칙은 두 반복의 최대 8초 영명령 XY drift가 상대 정책의
최대값보다 2배 초과하면 탈락시키는 것이었다. 71k의 최대 `8.009 mm`는
현재 정책 최대 `3.363 mm`의 `2.381508배`(약 `2.382배`)여서 탈락했다.
이 원래 규칙과 그 결과는 보존한다.

소유자는 **측정 데이터를 확인한 뒤**, 절대 의미가 없는 mm 규모 값의
상대 비율로 후보를 탈락시킨 문제를 인정하고 정정을 승인했다. 목표 tolerance가
약 `.1 m`인 조건에서 8초 8 mm는 무시할 수 있는 크기라는 판단이다.
이것은 사전 규칙을 지킨 선택으로 소급하지 않는, 데이터 확인 후 승인된 변경이다.

정정 규칙은 **8초 영명령 XY drift ≤20 mm, 낙상 0**이다. 이 조건을 만족하는
정책 중 Path A 최소 실효 vx가 낮은 정책을 우선한다. 71k는 drift
`1.754~8.009 mm`, 낙상 0이며 최소 실효 vx `.10 m/s`로 현재의 `.15`보다
낮아 선택한다. 정규 acceptance 초기화·launch·bridge 경로의 두 반복에서
71k의 vx `.10` 실제 `.043902~.057974`, `.15` 실제 `.150301~.150655 m/s`였다.

근거는 로컬 Go2 위키
`records/experiments/go2_local_navigation_g04_path_discrepancy_20261128.md`의
원문·정정 절과 AGX `.omo/evidence/g04-narrow-passage-nav2/path-discrepancy/summary.json`이다.
기존 조사에서 단일 요인 원인은 미확정이고 v1/v2 FAIL은 유지한다.
소유자는 이 상태에서 simulation 전용 v3 기준·구현·새 3회 실행을 승인했다.

2026-11-28 승인된 simulation 전용 G04다. 이 문서만 먼저 commit하고 이후
구현·계측 검사·native/colcon build·관련 tests·PR CI를 통과한 뒤 실행한다.
기준과 구현은 실행 뒤 바꾸지 않으며 세션 재시도·표본 대체는 없다.

- 기준 source: `37d8a18fc2e654ece1638cc0f65f22c5ff4fd27b`.
- 선행 근거: 로컬 Go2 위키 `records/experiments/go2_local_navigation_g04_geometry_feasibility_survey_20261128.md`의 38개 단면·정적 모델과 G03 v3 record.
- 실행 계보·고정 입력·변환·자세·명령 계측은 [G03 v3](G03_SAVED_MAP_NAV2_CRITERIA.md)를 유지한다.
- H3 map: `.omo/evidence/g02-headless-repeatability/run-3/frozen/wall-19.yaml`.
- YAML/PGM SHA256: `4dc279279c2b46bc4bc38b3b0ce5976724c8af822f8de5599533856f738b181f` / `e7a33e7980fe55eb937f9f45af61c58683a7b0659651a43a0a6f6c086fa45514`.
- world SHA256: `f164137d1b61d2c113df2e6f9fe9f0bb096f5c5085ec34547a2ed6e38ed39f2d`.
- robot SHA256: `2014a3d76e30f17ab9447d8a67bd015291f74fa4d71ae30d005f1a32bd693d4b`.
- policy SHA256: `100850a0b2cb463c7621f78fd273037af1f5a5c47cf9b2291c51a99b4307568b`.
- Nav2 YAML SHA256: `01f0680db3d6027462b669314d34645baa6e7965c8d7425ef2877afc866d4d97`.
- radius `.42`, inflation `.65`, resolution `.05`, NavFn `use_astar=false`, `allow_unknown=false`, tolerance `.1` 유지.
- 실행 전 실제 global/local parameter dump의 radius·inflation·resolution·padding `.01`과 planner 설정을 확인한다. 불일치·기록 누락은 instrument FAIL이다.
- world→map: `R(0.00006918148519170386) p + (-0.0014251051562314404,0.000045958254625307515)`. yaw에도 같은 각도를 더한다.
- fresh simulator/RL/AMCL, world 원점, Domain 41·loopback·acceptance discovery tag 격리다.

## 목표 순서와 좌표

좌표 단위는 m/rad다. 아래 42개 순서를 고정한다. 양성은 34개(복귀 포함),
음성은 4개, 경계는 접근 2개와 통과 2개다. map 표시는 소수 9자리이며
실제 전송은 위 변환의 full precision을 사용한다.

| ID | 종류 | world (x,y,yaw) | map (x,y,yaw) | 의도한 통로 |
| --- | --- | --- | --- | --- |
| C01 | positive | (.8,0,0) | (.798574893,.000101303,.000069181) | 대조 |
| C02 | positive | (1.5,-1,0) | (1.498644073,-.999850267,.000069181) | 대조 |
| C03 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| S01 | positive | (-4.2,0,-1.570796327) | (-4.201425095,-.000244604,-1.570727145) | P14 |
| S02 | positive | (-4.75,-1.6,-1.570796327) | (-4.751314403,-1.600282650,-1.570727145) | 접근 |
| S03 | positive | (-4.75,-3.1,3.141592654) | (-4.751210631,-3.100282646,3.141661835) | P01 |
| S04 | positive | (-6.7,-3.15,-1.570796327) | (-6.701207167,-3.150417550,-1.570727145) | P03 |
| S05 | positive | (-6.7,-5.25,0) | (-6.701061886,-5.250417545,.000069181) | P05 |
| S06 | positive | (-4,-5.25,1.570796327) | (-4.001061893,-5.250230755,1.570865508) | P02 |
| S07 | positive | (-3.9,-4.1,1.570796327) | (-3.901141452,-4.100223840,1.570865508) | P04 접근 |
| S08 | positive | (-3.9,-2.98,0) | (-3.901218935,-2.980223842,.000069181) | P04 |
| S09 | positive | (-2.4,-2.98,0) | (-2.401218939,-2.980120070,.000069181) | P06 |
| S10 | positive | (1.5,-3.1,1.570796327) | (1.498789354,-3.099850262,1.570865508) | 접근 |
| S11 | positive | (1.5,-1.7,3.141592654) | (1.498692500,-1.699850265,3.141661835) | P13 |
| S12 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| E01 | positive | (.6,1.845,0) | (.598447254,1.845087463,.000069181) | 접근 |
| E02 | positive | (2.445,1.845,-1.570796327) | (2.443447249,1.845215103,-1.570727145) | P26 |
| E03 | positive | (2.445,.25,0) | (2.443557594,.250215106,.000069181) | P27 |
| E04 | positive | (4.2,0,0) | (4.198574885,.000336520,.000069181) | P17 |
| E05 | positive | (5.2,-.38,0) | (5.198601171,-.379594297,.000069181) | 접근 |
| E06 | positive | (7.1,-.38,-1.570796327) | (7.098601167,-.379462852,-1.570727145) | P38 |
| E07 | positive | (7.1,-1.9,1.570796327) | (7.098706323,-1.899462849,1.570865508) | P29 |
| E08 | positive | (7.04,1.6,1.570796327) | (7.038464188,1.600532992,1.570865508) | P30 |
| E09 | positive | (4.2,0,3.141592654) | (4.198574885,.000336520,3.141661835) | 복귀 |
| E10 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| N01 | positive | (-.2,1.7,1.570796327) | (-.201542713,1.700032118,1.570865508) | 접근 |
| N02 | positive | (-.2,3.2,3.141592654) | (-.201646485,3.200032114,3.141661835) | P11 |
| N03 | positive | (-2.5,3.9,3.141592654) | (-2.501694907,3.899872995,3.141661835) | 접근 |
| N04 | positive | (-4,3.9,0) | (-4.001694903,3.899769223,.000069181) | P15 |
| N05 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| X01 | negative | (-3.2,-2.27,0) | (-3.201268056,-2.270175417,.000069181) | P07 |
| R01 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| X02 | negative | (-6.2,2.65,0) | (-6.201608421,2.649617027,.000069181) | P08 |
| R02 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| X03 | negative | (-6.2,3.85,0) | (-6.201691439,3.849617024,.000069181) | P09 |
| R03 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| X04 | negative | (5.9,2.08,0) | (5.898430983,2.080454124,.000069181) | P10 |
| R04 | positive | (0,0,0) | (-.001425105,.000045958,.000069181) | 복귀 |
| B01 | boundary | (5.3,-1.9,0) | (5.298706327,-1.899587375,.000069181) | 접근 |
| B02 | boundary | (7,-1.9,0) | (6.998706323,-1.899469767,.000069181) | P28 .88 m |
| B03 | boundary | (3.85,2.93,0) | (3.848372184,2.930312300,.000069181) | 접근 |
| B04 | boundary | (5.1,2.93,0) | (5.098372181,2.930398777,.000069181) | P25 .94 m |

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

## 실패 처리와 반복

일반 goal 실패는 재시도 없이 다음 사전 목표로 진행하고 FAIL을 보존한다.
timeout은 cancel 응답과 action terminal까지 각각 최대 10 s 안에 확인한다.
cancel/terminal 불완전·process/instrument 실패는 즉시 세션 종료 FAIL이다.
접촉·낙상·clearance<.10은 감지 즉시 안전 종료한다. 본 구간에서 발생하면
남은 목표 미실행과 함께 FAIL, 경계에서 발생하면 경계 관측 실패로 남긴다.

동일 기준·입력·구현·설정으로 fresh 세션 3회 순차 수행한다.
세션 1이 실패해도 2·3은 새 simulator/RL/AMCL로 각각 수행하며 대체 실행은 없다.
각 회의 모든 적용 gate PASS이고 세 회 모두 PASS일 때만 G04 PASS다.
한 회라도 FAIL이면 PR을 병합하지 않고 저장 로그만으로 진단한다.
PASS이면 PR을 병합하고 정확한 main CI success와 merge hash를 확인한다.
한국어 `G04/` progress에 run k/3 시작·끝, 모든 목표 시간/오차/min clearance,
recovery·경보·teardown verdict를 추가한다.

## v2 사전 등록 — 저속 응답·FREE 목표·정지 확인

v1의 세 실행은 **FAIL/FAIL/FAIL**, 전체 **FAIL**로 보존한다. v2는 아래 변경만
별도 등록하고, 이 문서의 독립 commit 뒤 구현 commit과 새 세션 3회를 실행한다.
v1 원시 자료를 덮어쓰지 않고 `.omo/evidence/g04-narrow-passage-nav2/v2/`에
v2 자료를 둔다. 소유자가 보는 기존 `live/progress.log`에는 `G04/v2`로 추가한다.

### 변경 이유와 저속 근거

같은 world·policy·bridge에서 각 명령마다 fresh headless simulator/RL을 시작해
각 8.05~8.15 sim s, 두 번 측정했다. 마지막 4초 독립 GT의 회귀 속도다.
단위는 전진 m/s, yaw rad/s이며 `low-speed/summary.json`과 24개 세션의
`truth.csv`, command 조건, 종료 receipt를 보존한다.

| 축 | 명령 | 실제 1 | 실제 2 |
| --- | --- | --- | --- |
| vx | .02 | .000420 | .000426 |
| vx | .04 | .004734 | .004708 |
| vx | .06 | .002470 | .002375 |
| vx | .083 | .001758 | .001981 |
| vx | .10 | .001513 | .001433 |
| vx | .15 | .041633 | .040797 |
| vx | .20 | .110424 | .113647 |
| vx | .30 | .213140 | .233422 |
| wz | .05 | .000822 | .000838 |
| wz | .10 | .001698 | .001708 |
| wz | .20 | .004471 | .005417 |
| wz | .40 | .231896 | .234758 |

`.10` 이하 전진은 초기 자세 이동 뒤 정상 속도가 progress 하한 `.05/10=.005`
아래다. 최소 유효 **시험 명령**은 `.15`, 전환은 `(.10,.15]`이며 정확한
물리 임계값은 이 표본으로 확정하지 않는다. `.15`는 정상 `.0408 m/s` 이상으로
progress 하한을 8배 넘는다. Nav2는 vy를 사용하지 않으므로 vy 시험은 해당 없다.
policy·RL 입력 구현·bridge 배율은 유지한다.

사용 controller는 `RotationShimController` 안의 `DWBLocalPlanner`다.
RPP cost scaling·min approach velocity는 사용하지 않는다. 기존 x 범위
`[0,.25]`, `vx_samples=10`, `sim_time=1`, `acc_lim_x=.5`에서 `.0833333333`은
`3*(.25/9)`인 이산 후보다. 기존 `min_speed_xy=.05`는 이 후보를 허용했다.
N04에서 이 후보가 반복 선택됐지만 critic별 점수는 v1에 없으므로 정확한
winning critic은 미확정이다. 낮은 명령에서 실제 진행이 사라지는 현상은
벽 없는 원점 부근에서도 재현돼 N04의 progress abort를 설명한다.

v2는 `FollowPath.min_vel_x: 0.0 -> 0.15` 한 값만 바꾼다. DWB의 전진 후보를
실측 유효 구간으로 제한한다. shim의 회전·목표 최종 zero와 모든 기존
progress/goal checker 값, 최대 속도, critics, radius/inflation은 유지한다.
실제 controller parameter도 매회 덤프해 `.15` 적용을 확인한다.

### 도달 목표의 FREE 배치

도달을 요구하는 양성 34개와 경계 4개는 동결 global costmap에서 목표 중심이
속한 cell의 cost가 **0**이어야 한다. 의도적으로 막힌 목으로 보내는 음성
X01~X04는 v1의 blocked/no-path 거부 조건과 좌표를 유지한다.

근거는 v1 `run-1/goal29_global_costmap.json`의 실제 OccupancyGrid다. FREE cell
중 원래 map XY와 Euclidean 거리가 가장 가까운 cell 중심을 선택한다. yaw는
유지하고 고정 역변환으로 world XY를 계산한다. inscribed(cost 99) cell 중심까지
최소 거리에서 반 cell 대각선 `.05/sqrt(2)`를 뺀 보수적 영역 여유가 `.20 m`
이상이어야 한다. 모든 38개 목표의 최소 보수적 여유는 `.214644664 m`다.
매회 실제 global costmap으로 같은 FREE·여유 gate를 확인하고 전부 기록한다.

아래는 변경하는 world XY 전부이며 다른 좌표·yaw는 v1과 같다. 실제 구현은
아래 9자리 좌표를 사용하고 map 좌표는 기존 고정 변환으로 계산한다.

| ID | old world XY | new world XY | old cost | 이동 m |
| --- | --- | --- | --- | --- |
| S05 | (-6.7,-5.25) | (-6.713933569,-5.184581478) | 49 | .066886 |
| S06 | (-4,-5.25) | (-4.013933535,-5.184768268) | 49 | .066703 |
| S07 | (-3.9,-4.1) | (-3.913819384,-3.534775166) | 57 | .565394 |
| S08 | (-3.9,-2.98) | (-3.913791712,-3.134775161) | 66 | .155388 |
| S09 | (-2.4,-2.98) | (-2.413791693,-3.134878933) | 66 | .155492 |
| E01 | (.6,1.845) | (.536547333,1.764917043) | 64 | .102174 |
| E02 | (2.445,1.845) | (2.436540439,1.664785597) | 77 | .180413 |
| E05 | (5.2,-.38) | (5.186395192,-.435404679) | 57 | .057051 |
| E07 | (7.1,-1.9) | (7.086312198,-1.635536139) | 89 | .264818 |
| N04 | (-4,3.9) | (-3.813314358,3.765218007) | 99 | .230256 |
| B01 | (5.3,-1.9) | (5.286315634,-1.585411611) | 99 | .314886 |
| B02 | (7,-1.9) | (7.036312197,-1.635532680) | 89 | .266949 |
| B03 | (3.85,2.93) | (3.786696114,3.914692230) | 99 | .986725 |

S07는 P04의 북쪽 출구로 이동하지만 S06→S07 구간이 같은 목을 요구하며
P02→P04→P06의 첫 횡단 순서는 유지한다. N04는 P15 서쪽, B01/B02는 P28
양쪽, B03/B04는 P25 양쪽을 유지한다. 계획과 GT의 실제 단면 횡단 조건은
그대로 적용하므로 도달이나 목표 배치만으로 통과를 면제하지 않는다.

### 경보·abort·teardown 전 안전 정지

경보 또는 세션 abort/정상 종료 시 먼저 Nav2 action 목표들에 cancel-all을
요청하고 즉시 기존 bridge command topic에 zero Twist를 발행한다.
zero를 50 Hz로 유지하면서 GT의 `.25 sim s` 차분 선속도 `<.03 m/s`와
각속도 `<.10 rad/s`가 연속 `1 sim s` 성립하는지 최대 `15 wall s` 확인한다.
확인 후에만 lifecycle teardown을 시작하며 zero는 teardown 중에도 유지한다.
확인 timeout·취소 미완료·표본 누락은 instrument FAIL이다.

새 정지 발행자는 실제 graph GID/node로 귀속하고, 정지 요청 뒤의 모든 6축
zero만 허용한다. 그 전의 명령·nonzero·미식별 sender는 기존 기준대로 FAIL이다.
서로 다른 Nav2 GID의 `.25 s` 중첩 기준도 그대로다. 정지 발행자 허용은
주행 명령의 외부 sender를 면제하는 규칙이 아니다.

경보 최초 native physics frame(일반 종료는 정지 요청 시각)부터 physics 종료까지
최대 GT XY 이동과 최소 clearance를 매 frame으로 기록한다. 새 적용 gate는
**최대 이동 ≤.10 m**, **최소 clearance ≥경보 시 clearance−.05 m**,
**teardown 시작 전 연속 정지 확인**, **zero 명령 귀속 완전성**이다.
경계에서도 이 정지 gate와 계측·종료 조건은 적용한다. 경계의 주행 성능
제외와 본 구간의 기존 clearance≥.10 m는 유지한다.

사전 강제 시험은 실제 Nav2 목표로 이동 중 경보를 발생시켰다.
`safety-probe/forced-alert-2/result.json`: NavigateToPose/FollowPath 각각 취소 1,
terminal CANCELED(5), zero 첫 발행 약 `3.23 ms`, sim `10.70~11.70` 정지 확인
뒤 teardown이다. 최대 이동 `.028971744 m`, clearance
`1.166786270 -> 1.146724020 m`로 두 상한을 만족했다. 여섯 FINALIZED·SIGINT만
사용·잔류 0이다. 첫 진단의 physics 옵션 누락은 `forced-alert/result.json`의
instrument FAIL로 보존하며 v2 세 실행 표본에 포함하지 않는다.

### v2 판정

위 FREE 배치·controller 값 확인·post-alert 정지 gate 외 모든 v1 수치와
판정·경계 제외를 유지한다. 새 instrument gate도 누락 시 FAIL이다.
CI가 녹색인 동일 implementation commit으로 fresh simulator/RL/AMCL 세션
3회를 순차 실행한다. 재시도·표본 교체·실행 사이 변경은 없다.
각 세션의 모든 적용 기준을 만족하고 **3/3**일 때만 PASS이며 그때만 PR #8을
병합하고 main CI를 확인한다. 하나라도 FAIL이면 병합하지 않고 로그로 진단한다.
