<!-- 목적: 단위 안정화 실험의 입력·결과·한계 탐색. 링크를 통해 당시 증거로 이동하며
현재 실행 절차는 DEVELOPMENT/SIM_SESSION을 따른다. -->
# 2026년 11월 simulation 안정화 기록

변경 이유, 당시 검증 결과와 남은 경계를 조회할 때 사용한다.
현재 실행은 [개발·실행 안내](../DEVELOPMENT.md)와
[SIM_SESSION](../../src/go2_nav2/SIM_SESSION.md)을 따른다.
각 기록의 package 경로·caller·미해결 항목은 해당 단위 시점의 사실이다.
G02의 보존 GUI·모듈 소스 17개는 현재
[`wall_hug/harness`](../../src/go2_mujoco_lidar/test/wall_hug/harness/)에 있으며,
원시 자료·출력 디렉터리는 당시 위치를 유지한다.

| 기록 | 내용 |
| --- | --- |
| [W04_BOUNDARIES](package-boundaries.md) | core 4개·optional 5개·tools 1개로 패키지 경계 이관 |
| [W05_SESSION_EVIDENCE](session-evidence.md) | W05 지도 세션·tf2·당시 bridge 제한 관찰 |
| [W06_CLEANUP](runtime-cleanup.md) | 미사용 코드·종료/DDS 공통화와 LiDAR 기본값 |
| [W07_STABILIZATION](acceptance-stabilization.md) | 시험 oracle·종료 원인·실제 반복 수용 결과 |
| [W07_TEST_INVENTORY](test-inventory.md) | 시험 파일별 분류와 Release 음성 대조 |
| [F02_MAPPING](mapping-route.md) | 정책 제어 하한·13점 경로·긴 epoch와 세 번의 수용 |
| [F03_RUNTIME](persistent-runtime.md) | 영구 dependency·기본 install 경로와 임시 산출물 정리 |
| [F04_GUI_CLOCK](gui-clock.md) | 공유 GUI 정수 epoch clock·mutex와 장시간 pairing 검증 |
| [F05_GUI_REPAIRS](gui-repairs.md) | 실제 관절 TF·mesh-free 표시·durable 지도 reset·단일 종료 명령 |
| [G02_WALL_HUG](wall-follow-mapping.md) | 벽 근접 오연결 재현·gate 비교·수정 중단과 제품 복원 |
| [G02_FORMAL_TESTS](mapping-regression-tests.md) | 하니스 정식 pytest/CTest 편입·기록 재생·자료 고정과 검증 경계 |
| [G02_COUNTERFACTUAL_REPLAY](loop-gate-replay.md) | 격리 Karto/Ceres·12개 raw dataset·motion/yaw gate·robust loss 비교와 잔여 이중벽 진단 |
| [G02_RUNTIME_GATE](loop-gate-runtime.md) | built SDK 24회 동등성·거리 1 m GUI FAIL·정상 loop 거부 전체와 reader 판정 |
| [G02_GT_FLOOR_THRESHOLDS](mapping-thresholds.md) | 독립 GT 하한·반 셀/한 셀 여유·완주별 doubled gate·simulation smear .03 |
| [G02_DOUBLED_WALL_FACES](wall-face-measurement.md) | 실제 두 면 배정·normal 예산 재사용·24개 연속 node 이동·known-bad·run 10 재판정 |
| [W08_CLOSEOUT](stabilization-closeout.md) | 문서·아카이브·전체 빌드/test 마감 |

의존성 검증은 [simulator](../../third_party/unitree_mujoco/README.md)와
[tf2](../../third_party/tf2/README.md)에, 재실행 명령은
[acceptance](../../src/go2_mujoco_lidar/test/acceptance/README.md)와
[headless](../../src/go2_mujoco_lidar/test/headless/README.md)에 둔다.
9월 미추적 실험의 보존 위치는 [archive index](../../verification/archive-index.md)다.
