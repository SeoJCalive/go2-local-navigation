<p align="center"><a href="README.md">English</a> | <b>한국어</b></p>

<p align="center"><sub>Go2 지도 작성과 내비게이션 · 2026 · 시뮬레이션</sub></p>

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset=".github/readme/banner-dark.png">
    <img src=".github/readme/banner.png" alt="Go2 Local Navigation: LiDAR로 지도를 만들고 방 사이를 이동합니다." width="100%">
  </picture>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat-square&amp;logo=ros&amp;logoColor=white" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Nav2-007E6E?style=flat-square" alt="Nav2">
  <img src="https://img.shields.io/badge/MuJoCo-526777?style=flat-square" alt="MuJoCo">
  <img src="https://img.shields.io/badge/slam__toolbox-007E6E?style=flat-square" alt="slam_toolbox">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&amp;logo=cplusplus&amp;logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&amp;logo=python&amp;logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/License-Apache--2.0-455A64?style=flat-square" alt="Apache-2.0 라이선스">
</p>

<p align="center">
  <a href="#overview">소개</a> · <a href="#mapping-navigation">지도 작성 → 내비게이션</a> · <a href="#results">결과</a> · <a href="#how-it-works">동작 방식</a> · <a href="#run">실행</a>
</p>

<p align="center">
  <img src=".github/readme/hero.gif" alt="같은 시점의 MuJoCo 로봇 확대 화면과 RViz 지도: 지정한 세 목표에 도달하는 Go2" width="100%">
  <br><sub>RViz에서 목표를 지정하면 세 방으로 이동합니다. MuJoCo와 RViz는 같은 영상 프레임이며, 로봇 쪽은 확대했습니다. 약 23배속입니다.</sub>
  <br><a href="https://github.com/SeoJCalive/go2-local-navigation/releases/download/demo-videos/rviz-three-goals-5x.mp4">전체 영상 · 목표 3개 주행 (5배속)</a>
</p>

<br>

<a id="overview"></a>
## 소개

MuJoCo에서 LiDAR 지도를 만들고, 저장한 지도로 Unitree Go2를 방 사이로 이동시키는 ROS 2 워크스페이스입니다. Nav2의 속도 명령은 별도 FIFO 브리지를 거쳐 외부 RL 보행 정책에 전달됩니다.

<table>
  <tr>
    <td width="33%" valign="top"><b>SLAM 지도 작성</b><br><br>벽을 따라 이동하며 가상 LiDAR 스캔을 SLAM Toolbox에 입력합니다. 만든 지도는 다음 세션에서 쓰도록 저장합니다.</td>
    <td width="33%" valign="top"><b>저장 지도로 이동</b><br><br>AMCL이 지도 위의 위치를 추정합니다. NavFn과 DWB가 RViz 목표를 주행 명령으로 바꿉니다.</td>
    <td width="33%" valign="top"><b>몸체 크기를 반영한 경로</b><br><br>로봇 외곽(footprint)을 직사각형으로 바꿔 동쪽 문 접근 경로를 열었습니다. DWB 점수를 바탕으로 외곽 충돌 평가항의 가중치를 조정했습니다.</td>
  </tr>
</table>

<a id="mapping-navigation"></a>
## 지도 작성 → 내비게이션

MuJoCo에서 벽을 따라 이동하는 동안 SLAM Toolbox가 지도를 만듭니다. 저장한 지도(YAML + PGM)를 위치 추정과 아래 내비게이션 실험에 다시 사용합니다.

<p align="center">
  <img src=".github/readme/mapping.gif" alt="MuJoCo에서 벽을 따라 이동하는 화면과 빈 상태에서 완성되어 가는 RViz 지도" width="100%">
  <br><sub>MuJoCo 주행과 RViz 지도 작성 과정을 75배속으로 보여 줍니다. 이 녹화는 아래 SLAM 결과와 별도 실행입니다.</sub>
  <br><a href="https://github.com/SeoJCalive/go2-local-navigation/releases/download/demo-videos/slam-mapping-5x.mp4">전체 영상 · SLAM 지도 작성 (5배속)</a>
</p>

<p align="center"><img src=".github/readme/flow.svg" width="100%" alt="LiDAR → SLAM → 저장 지도 → AMCL → NavFn과 DWB → 별도 FIFO 브리지 → 외부 RL 보행 정책"></p>

지도 작성과 위치 추정은 별도 모드로 실행합니다. 저장 지도를 불러온 뒤에도 레이저 스캔과 이동량 추정값은 AMCL에 계속 입력됩니다.

<a id="results"></a>
## 결과

분수는 전체 검사 중 통과한 수를 나타내며, 데모 행은 도달한 목표 수를 나타냅니다. 내비게이션 시간은 각 목표를 수행한 시간의 합계이고, 지도 작성 시간은 전체 실행 시간입니다. 수치는 반올림했습니다.

| 실험 | 기록된 결과 | 시간 | 최소 여유 거리 |
| :--- | :--- | ---: | ---: |
| SLAM 지도 작성 | 지도 저장 · 최대 위치 오차 **0.08 m** | 28분 | — |
| 넓은 공간 코스, 목표 5개 | **17/17 검사** | 3분 14초 | 0.41 m |
| 지도에 없는 박스 우회 | **20/20 검사** | 55초 | 0.38 m |
| 세 방 코스, 목표 3개 | **16/16 검사** | 7분 42초 | 0.15 m |
| RViz 클릭 데모 | **3/3 목표 도달** | 6분 56초 | 0.10 m |

<table>
  <tr>
    <td width="50%" valign="top"><h3>가상 공간을 지도로</h3><a href=".github/readme/mapping.png"><img src=".github/readme/mapping.png" alt="MuJoCo 실내 배치와 RViz에 표시한 저장 지도"></a><p>MuJoCo 배치와 저장한 SLAM 지도입니다. AMCL과 Nav2가 이 지도를 사용합니다.</p></td>
    <td width="50%" valign="top"><h3>한 목표에서 세 목표로</h3><a href=".github/readme/before-after.png"><img src=".github/readme/before-after.png" alt="원형 로봇 외곽을 쓴 데모는 목표 하나, 직사각형과 ObstacleFootprint를 적용한 데모는 세 목표에 도달"></a><p>원형은 1/3, 직사각형 + ObstacleFootprint는 3/3 목표에 도달했습니다. 왼쪽 초록 선은 목표 2에서 남은 경로이며, 목표 3에서는 새 경로를 만들지 못했습니다.</p></td>
  </tr>
  <tr>
    <td width="50%" valign="top"><h3>통과 여유 측정</h3><a href=".github/readme/clearance.png"><img src=".github/readme/clearance.png" alt="시뮬레이터에서 측정한 주행 경로와 몸체 자세: 최소 여유 거리 약 0.09 m 지점"></a><p>직사각형으로 바꾼 첫 주행은 모든 목표에 도달했지만, 최소 여유 거리 0.09 m로 미리 정한 기준 0.10 m를 통과하지 못했습니다.</p></td>
    <td width="50%" valign="top"><h3>제어기의 선택 확인</h3><a href=".github/readme/critic-scores.png"><img src=".github/readme/critic-scores.png" alt="ObstacleFootprint 가중치 0.2로 세 방과 넓은 공간을 주행할 때 DWB가 선택한 후보의 점수"></a><p>DWB 점수로 선택된 주행 후보의 비용을 확인합니다. 가중치를 0.2로 낮춘 다음 주행에서는 세 방 코스의 최소 여유 거리 0.15 m를 기록했습니다.</p></td>
  </tr>
</table>

<a id="how-it-works"></a>
## 구현 과정

> **만든 지도를 다음 주행에 다시 씁니다.**
> 가상 LiDAR로 지도를 저장하고, 다음 위치 추정 세션에서 AMCL과 Nav2가 그 지도를 불러옵니다.

> **몸체 크기를 로봇 외곽에 반영합니다.**
> 전역·지역 비용 지도는 이전 원형 대신 기준 자세에서 측정한 0.72 × 0.39 m 직사각형에 여유 폭 0.05 m를 더해 사용합니다.

> **판정 기준은 주행 전에 고정합니다.**
> 위치와 물체 사이의 여유 거리를 시뮬레이터 상태에서 직접 얻어 AMCL 추정과 별도로 판정합니다.

> **제어기가 선택한 이유를 로그로 확인합니다.**
> DWB 평가항별 점수와 방향 정렬 로그를 실제 통과 상황과 비교합니다.

> **Nav2 속도 명령을 외부 보행 정책에 전달합니다.**
> 별도 FIFO 브리지가 속도 명령을 MuJoCo 조이스틱 입력으로 바꿔 외부 RL 보행 정책에 전달합니다.

<a id="run"></a>
## 실행

Ubuntu 22.04와 ROS 2 Humble을 사용합니다. [개발·빌드 안내](docs/DEVELOPMENT.md)에 따라 시뮬레이터·외부 보행 정책·FIFO 브리지를 준비한 뒤, [세션 안내](src/go2_nav2/SIM_SESSION.md)에 따라 지도 작성 또는 저장 지도를 이용한 위치 추정을 시작합니다.

<details>
<summary><b>명령과 설정</b></summary>

<br>

전체 설치 순서는 [개발 안내](docs/DEVELOPMENT.md#최초-준비와-빌드)에 있습니다. Unitree 메시지와 고정 버전의 [MuJoCo 시뮬레이터](third_party/unitree_mujoco/README.md), [tf2](third_party/tf2/README.md), [SLAM 런타임](third_party/slam_toolbox/README.md)을 준비합니다. 필요한 ROS 환경을 불러온 뒤 빌드합니다.

```bash
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

세션 안내에 따라 다른 실행과 분리된 0이 아닌 ROS 도메인에서 시뮬레이터·보행 정책·브리지를 시작합니다. `SIM_PID`에 시뮬레이터의 프로세스 ID를 지정한 뒤 실행합니다.

```bash
ros2 launch go2_mujoco_lidar go2_sim_navigation.launch.py \
  simulator_pid:="$SIM_PID" mode:=mapping
```

`sim_save_map`으로 지도를 저장하고 지도 작성 세션을 종료합니다. 저장 지도와 로봇의 현재 위치·방향을 초기값으로 지정해 `mode:=localization`으로 시작하고, AMCL 초기화 뒤 RViz에서 목표를 보냅니다. 종료할 때는 안내 문서의 순서를 따릅니다.

</details>

<details>
<summary><b>기술 구성과 폴더</b></summary>

<br>

| 구성 | 역할 |
| --- | --- |
| C++ / Python | 광선 추적 LiDAR, 이동량 추정값 변환, 실행 설정, 지도 저장, 계측 도구 |
| SLAM Toolbox / AMCL | 지도 작성 / 저장 지도 위치 추정 |
| NavFn / rotation shim + DWB | Dijkstra 경로 탐색 / 방향 정렬과 예측 주행 궤적 평가 |
| 비용 지도(costmap) | 정적 지도, 스캔으로 감지한 장애물, 장애물 주변 비용 · 동일한 직사각형 로봇 외곽 |
| 외부 정책 / 별도 FIFO 브리지 | 보행 / 속도를 조이스틱 입력으로 변환 |

| 경로 | 내용 |
| --- | --- |
| [`src/description`](src/description) | 로봇 모델과 정적 TF |
| [`src/go2_inputs`](src/go2_inputs) | 점군 입력 검사, 스캔 변환, 이동량 추정값 처리 |
| [`src/go2_mujoco_lidar`](src/go2_mujoco_lidar) | 가상 센서, 실행 설정, 지도 저장, 테스트 도구 |
| [`src/go2_nav2`](src/go2_nav2) | SLAM·AMCL·Nav2 설정과 세션 시작·종료 관리 |
| [`optional/real_robot`](optional/real_robot) | 실물 연동 후보 패키지 |
| [`tools/go2_validation`](tools/go2_validation) | 사전 점검과 실제 명령을 보내지 않는 검증 |
| [`third_party`](third_party) / [`docs`](docs) / [`verification`](verification) | 의존성 설치, 기준, 검증 기록 |

[내비게이션 실행 설정](src/go2_mujoco_lidar/launch/go2_sim_navigation.launch.py)은 `cmd_vel`의 발행 위치를 `/go2_nav2/shadow_cmd_vel`로 바꿉니다. 브리지는 이 속도 명령을 조이스틱 입력으로 바꿉니다. [센서 파이프라인](src/go2_mujoco_lidar/README.md), [Nav2 설정](src/go2_nav2/config/nav2_mujoco.yaml), [지도 저장기](src/go2_mujoco_lidar/go2_mujoco_lidar/sim_save_map.py)에 세부 내용이 있습니다.

</details>

<details>
<summary><b>평가 방법</b></summary>

<br>

내비게이션 표의 각 결과는 기준을 미리 정한 시뮬레이션 단일 실행이고, RViz는 탐색 데모이며, 저장 지도는 지도 작성 5회 중 한 번의 결과입니다.

녹화한 지도 작성 실행은 지도를 저장했지만 최대 위치 오차가 0.20 m로 기준 0.10 m를 넘었습니다. 결과표와 내비게이션은 다른 지도 작성 실행을 사용합니다.

지도·가상 환경·보행 정책·목표 순서·제한 시간·판정 기준은 각 실행 전에 고정합니다. 실제 위치는 시뮬레이터의 로봇 위치·자세 상태에서 얻고, 물리 계산의 각 단계에서 움직이는 다리까지 포함해 여유 거리를 측정합니다. 내비게이션 통과 조건은 목표 도달, 종점 XY 오차 0.30 m 이하, 여유 거리 0.10 m 이상, 바닥 외 접촉 없음, 낙상 없음입니다. 명령과 TF를 발행하는 주체, 계획 경로와 실제 경로의 대응, 안전 정지, 세션 종료와 잔여 프로세스 정리는 별도로 검사합니다.

넓은 공간 코스는 방향별 통로를, 박스 코스는 지도에 없는 장애물 우회를 검사합니다. 박스 코스의 계획 거리 기준과 넓은 공간 코스의 경로 대응 판정 범위는 앞선 실패 뒤 수정했으며, 표의 재실행에는 각각 미리 등록한 수정 기준을 적용했습니다.

저장 지도의 해상도는 0.05 m이며, 지도 작성에는 별도의 접촉 깊이·지속 시간 기준을 적용합니다. 박스 행은 로봇 외곽을 원형으로 설정했을 때의 결과입니다.

[수용 시험 절차](src/go2_mujoco_lidar/test/acceptance/README.md), [내비게이션 판정 기준](docs/navigation-acceptance-criteria.md), [시뮬레이터 계측](docs/clearance-instrumentation.md), [지도 작성 검사](src/go2_mujoco_lidar/test/wall_hug/README.md)를 참고합니다.

</details>

<details>
<summary><b>디버깅: 로봇 외곽, 통과 여유, 평가 점수</b></summary>

<br>

**1. 길의 연결 여부와 비용을 따로 봅니다.** 로봇 외곽을 반지름 0.42 m 원형으로 잡으면 저장된 비용 지도에서 남동쪽 방으로 가는 길이 끊겼습니다. 장애물 주변 비용 설정을 9가지로 바꿔도 북동쪽에서 남동쪽으로 가는 경로는 생기지 않았습니다. 직사각형으로 바꾸자 폭 1.2 m인 동쪽 문에 접근하는 경로가 생겼습니다.

<p align="center"><a href=".github/readme/footprint-plans.png"><img src=".github/readme/footprint-plans.png" alt="원형과 여유 폭 0.05 m를 더한 직사각형의 오프라인 NavFn 경로 비교" width="100%"></a></p>

원형도 남서쪽에서 북동쪽으로 갈 때는 폭 0.94 m인 아래쪽 틈을 지나는 경로를 만들었습니다. 직사각형은 동쪽 문을 택했고, 북동쪽에서 남동쪽으로 가는 경로도 만들었습니다.

**2. 실제 주행의 여유 거리를 측정합니다.** ObstacleFootprint 가중치 1.0에서는 모든 목표에 도달했지만 16개 검사 중 15개만 통과했습니다. 오른쪽 뒤 허벅지와 북동쪽 장애물 사이의 여유가 약 0.09 m로 내려가 미리 정한 기준 0.10 m를 통과하지 못했습니다.

**3. 선택된 명령을 기록합니다.** DWB와 방향 정렬 로그를 기록하고 가중치를 0.2로 낮춘 다음 주행은 최소 여유 거리 0.15 m로 16/16을 통과했습니다. 넓은 공간 코스를 다시 달렸을 때는 0.49 m로 17/17을 통과했습니다. 세 방 코스의 최소 여유 지점에서 선택된 주행 후보의 총점 약 90 중 BaseObstacle이 약 86, ObstacleFootprint가 약 2.5였습니다. 같은 평가에서 후보 6개는 ObstacleFootprint가 거부했습니다.

현재 설정은 직사각형과 가중치 0.2를 유지합니다. 평상시에는 DWB 평가 결과를 발행하지 않고 제어기 DEBUG 로그도 강제로 켜지 않습니다.

변경: [직사각형 로봇 외곽](https://github.com/SeoJCalive/go2-local-navigation/pull/15), [평가 점수 실험](https://github.com/SeoJCalive/go2-local-navigation/pull/16), [진단 기본값](https://github.com/SeoJCalive/go2-local-navigation/pull/17).

</details>

[Apache-2.0](LICENSE). 의존성과 보행 정책의 라이선스는 각 원본 프로젝트를 따릅니다.
