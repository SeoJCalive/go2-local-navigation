<p align="center"><b>English</b> | <a href="README.ko.md">한국어</a></p>

<p align="center"><sub>Go2 mapping &amp; navigation · 2026 · Simulation</sub></p>

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset=".github/readme/banner-dark.png">
    <img src=".github/readme/banner.png" alt="Go2 Local Navigation: build a LiDAR map, then navigate between rooms." width="100%">
  </picture>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat-square&amp;logo=ros&amp;logoColor=white" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Nav2-007E6E?style=flat-square" alt="Nav2">
  <img src="https://img.shields.io/badge/MuJoCo-526777?style=flat-square" alt="MuJoCo">
  <img src="https://img.shields.io/badge/slam__toolbox-007E6E?style=flat-square" alt="slam_toolbox">
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&amp;logo=cplusplus&amp;logoColor=white" alt="C++">
  <img src="https://img.shields.io/badge/Python-3776AB?style=flat-square&amp;logo=python&amp;logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/License-Apache--2.0-455A64?style=flat-square" alt="Apache-2.0 license">
</p>

<p align="center">
  <a href="#overview">Overview</a> · <a href="#mapping-navigation">Mapping → Navigation</a> · <a href="#results">Results</a> · <a href="#how-it-works">How it works</a> · <a href="#run">Run</a>
</p>

<p align="center">
  <img src=".github/readme/hero.gif" alt="Synchronized MuJoCo robot zoom and RViz map: the Go2 reaches three clicked goals." width="100%">
  <br><sub>Three goals in RViz, three rooms reached. MuJoCo and RViz share the same video frames; the robot view is enlarged. About 23× speed.</sub>
  <br><a href="https://github.com/SeoJCalive/go2-local-navigation/releases/download/demo-videos/rviz-three-goals-5x.mp4">Full video · three goals (5×)</a>
</p>

<br>

<a id="overview"></a>
## Overview

This ROS 2 workspace builds a LiDAR map in MuJoCo, then uses the saved map to navigate a Unitree Go2 between rooms. Nav2 velocity commands reach an external RL walking policy through a separate FIFO bridge.

<table>
  <tr>
    <td width="33%" valign="top"><b>SLAM mapping</b><br><br>A route along the walls feeds simulated LiDAR scans to SLAM Toolbox. The map is saved for the next session.</td>
    <td width="33%" valign="top"><b>Saved-map navigation</b><br><br>AMCL localizes on that map. NavFn and DWB turn RViz goals into motion requests.</td>
    <td width="33%" valign="top"><b>Measured footprint</b><br><br>A rectangular footprint opens the east-door approach. Logged DWB scores guide the next adjustment to the footprint critic's weight.</td>
  </tr>
</table>

<a id="mapping-navigation"></a>
## Mapping → Navigation

The mapping run follows the walls in MuJoCo while SLAM Toolbox builds the map. The saved map (YAML + PGM) is reused for localization and the navigation runs below.

<p align="center">
  <img src=".github/readme/mapping.gif" alt="MuJoCo wall-following route beside an RViz map growing from empty to complete" width="100%">
  <br><sub>MuJoCo and the growing RViz map at 75×. This recorded run is separate from the SLAM result below.</sub>
  <br><a href="https://github.com/SeoJCalive/go2-local-navigation/releases/download/demo-videos/slam-mapping-5x.mp4">Full video · SLAM mapping (5×)</a>
</p>

<p align="center"><img src=".github/readme/flow.svg" width="100%" alt="LiDAR → SLAM → saved map → AMCL → NavFn and DWB → separate FIFO bridge → external RL walking policy"></p>

Mapping and localization run in separate modes. Scan and odometry continue to feed AMCL after the saved map is loaded.

<a id="results"></a>
## Results

Fractions count acceptance checks, except the demo row, which counts reached goals. Navigation times add up the time spent on each goal; mapping time covers the full run. Values are rounded.

| Experiment | Recorded result | Time | Minimum clearance |
| :--- | :--- | ---: | ---: |
| SLAM mapping | Map saved; max pose error **0.08 m** | 28 min | — |
| Wide course, 5 goals | **17/17 checks** | 3 min 14 s | 0.41 m |
| Unmapped box detour | **20/20 checks** | 55 s | 0.38 m |
| Three-room course, 3 goals | **16/16 checks** | 7 min 42 s | 0.15 m |
| RViz click demo | **3/3 goals** | 6 min 56 s | 0.10 m |

<table>
  <tr>
    <td width="50%" valign="top"><h3>From the scene to a map</h3><a href=".github/readme/mapping.png"><img src=".github/readme/mapping.png" alt="MuJoCo indoor layout beside the saved SLAM map displayed in RViz"></a><p>The MuJoCo layout and its saved SLAM map. AMCL and Nav2 use this map for navigation.</p></td>
    <td width="50%" valign="top"><h3>From one goal to three</h3><a href=".github/readme/before-after.png"><img src=".github/readme/before-after.png" alt="Circular-footprint demo: one goal reached; rectangle and footprint critic: three reached"></a><p>Circle: 1/3 goals. Rectangle + footprint critic: 3/3. The left green line remains from goal 2; goal 3 produced no new plan.</p></td>
  </tr>
  <tr>
    <td width="50%" valign="top"><h3>Measure the passage</h3><a href=".github/readme/clearance.png"><img src=".github/readme/clearance.png" alt="Ground-truth path and body poses where measured clearance reached about 0.09 m"></a><p>The first rectangle run reached all goals, but its 0.09 m clearance missed the fixed 0.10 m criterion.</p></td>
    <td width="50%" valign="top"><h3>Read the controller's choices</h3><a href=".github/readme/critic-scores.png"><img src=".github/readme/critic-scores.png" alt="Selected DWB trajectory scores for the three-room and wide courses at footprint critic scale 0.2"></a><p>DWB scores expose the selected trajectory's costs. The next scale-0.2 run recorded 0.15 m minimum clearance in the three-room course.</p></td>
  </tr>
</table>

<a id="how-it-works"></a>
## How it was built

> **The saved SLAM map is used again.**
> Simulated LiDAR builds the map; a later localization session reloads it for AMCL and Nav2.

> **The footprint follows the measured body rectangle.**
> Both costmaps use a nominal 0.72 × 0.39 m rectangle with 0.05 m padding, rather than the earlier circle.

> **Acceptance criteria are fixed before each run.**
> Simulator state supplies robot pose and clearance between physical shapes independently of AMCL.

> **Controller choices are measured from logs.**
> DWB critic scores and rotation-shim logs connect the chosen command with the observed passage.

> **Nav2 velocity commands reach an external walking policy.**
> A separate FIFO bridge converts them into MuJoCo joystick inputs for the external RL policy.

<a id="run"></a>
## Run

Use Ubuntu 22.04 and ROS 2 Humble. Follow the [development and build guide](docs/DEVELOPMENT.md) to prepare the simulator, external walking policy and FIFO bridge, then use the [session guide](src/go2_nav2/SIM_SESSION.md) for mapping or saved-map localization.

<details>
<summary><b>Commands and setup</b></summary>

<br>

The [development guide](docs/DEVELOPMENT.md#최초-준비와-빌드) gives the full setup order. Prepare the Unitree message overlay and the pinned [MuJoCo simulator](third_party/unitree_mujoco/README.md), [tf2](third_party/tf2/README.md) and [SLAM overlay](third_party/slam_toolbox/README.md). Source the required ROS overlays, then build:

```bash
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

Start the simulator, walking policy and bridge in an isolated nonzero ROS domain as described in the session guide. Set `SIM_PID` to the simulator process, then:

```bash
ros2 launch go2_mujoco_lidar go2_sim_navigation.launch.py \
  simulator_pid:="$SIM_PID" mode:=mapping
```

Save the map with `sim_save_map`, stop mapping, then use `mode:=localization` with that map and the robot's current initial pose. Send RViz goals after AMCL initialization. Follow the guide's lifecycle shutdown order.

</details>

<details>
<summary><b>Tech stack and folders</b></summary>

<br>

| Component | Role |
| --- | --- |
| C++ / Python | Raycast LiDAR, odometry adapters, launch, map saving and measurement tools |
| SLAM Toolbox / AMCL | Mapping / saved-map localization |
| NavFn / rotation shim + DWB | Dijkstra planning / heading alignment and trajectory scoring |
| Costmaps | Static map, scan obstacles and inflation; shared rectangular footprint |
| External policy / separate FIFO bridge | Walking / velocity-to-joystick conversion |

| Path | Contents |
| --- | --- |
| [`src/description`](src/description) | Robot model and static TF |
| [`src/go2_inputs`](src/go2_inputs) | Cloud gate, scan conversion and odometry |
| [`src/go2_mujoco_lidar`](src/go2_mujoco_lidar) | Simulated sensors, launch, map saving and test harnesses |
| [`src/go2_nav2`](src/go2_nav2) | SLAM, AMCL, Nav2 configuration and session lifecycle |
| [`optional/real_robot`](optional/real_robot) | Real-robot integration candidates |
| [`tools/go2_validation`](tools/go2_validation) | Preflight and shadow validation |
| [`third_party`](third_party) / [`docs`](docs) / [`verification`](verification) | Dependency setup, criteria and verification records |

The [navigation launch](src/go2_mujoco_lidar/launch/go2_sim_navigation.launch.py) remaps `cmd_vel` to `/go2_nav2/shadow_cmd_vel`. The bridge converts that velocity request into joystick inputs. See the [sensor pipeline](src/go2_mujoco_lidar/README.md), [Nav2 configuration](src/go2_nav2/config/nav2_mujoco.yaml) and [map saver](src/go2_mujoco_lidar/go2_mujoco_lidar/sim_save_map.py).

</details>

<details>
<summary><b>Evaluation method</b></summary>

<br>

Navigation acceptance rows are single simulation runs with criteria fixed in advance; the RViz demo is exploratory, and the saved map comes from one of five mapping runs.

The recorded mapping run saved its map but measured 0.20 m maximum pose error against a 0.10 m criterion. The results table and navigation use a different mapping run.

The map, world, policy, goal order, time limits and acceptance criteria are fixed before each run. Simulator free-joint state supplies ground-truth pose; clearance measurements at each physics step include the moving legs. Navigation requires goal completion, terminal XY error at most 0.30 m, clearance at least 0.10 m, no contact with surfaces other than the floor and no falls. Command/TF ownership, correspondence between the plan and the driven path, safety stop, lifecycle and cleanup are checked separately.

The wide course checks directional passages; the box course checks a detour around an obstacle absent from the map. The box course's planned-distance threshold and the wide course's boundary for matching planned and driven paths were revised after earlier failed runs; each reported rerun used its registered revision.

The saved map has 0.05 m cells; mapping uses its own contact-depth and duration criteria. The box row uses the earlier circular-footprint configuration.

See the [acceptance procedure](src/go2_mujoco_lidar/test/acceptance/README.md), [navigation criteria](docs/navigation-acceptance-criteria.md), [simulation measurements](docs/clearance-instrumentation.md) and [mapping checks](src/go2_mujoco_lidar/test/wall_hug/README.md).

</details>

<details>
<summary><b>Debugging: footprint, passage and critic scores</b></summary>

<br>

**1. Separate connectivity from cost.** The 0.42 m circular radius disconnected the southeast room in the saved costmap. Nine inflation settings changed costs but did not create the northeast-to-southeast route. The rectangle opened the approach to the 1.2 m east door.

<p align="center"><a href=".github/readme/footprint-plans.png"><img src=".github/readme/footprint-plans.png" alt="Offline NavFn plans with the circle and a rectangle padded by 0.05 m" width="100%"></a></p>

The circle could still plan through the 0.94 m lower opening on the southwest-to-northeast leg. The rectangle selected the east door and also generated the northeast-to-southeast leg.

**2. Measure the drive.** At footprint critic scale 1.0, all goals were reached but the run scored 15/16. The right rear thigh passed the northeast obstacle with about 0.09 m clearance, below the 0.10 m criterion.

**3. Record the chosen command.** With DWB and rotation-shim logs, the next scale-0.2 run scored 16/16 with 0.15 m minimum clearance; a repeat of the wide course scored 17/17 with 0.49 m. At the three-room minimum, BaseObstacle contributed about 86 of the selected trajectory's total score of 90; ObstacleFootprint contributed about 2.5. Six candidates were rejected by the footprint critic in that evaluation.

The current configuration retains the rectangle and scale 0.2. Routine DWB evaluation publication and forced controller DEBUG logging are off.

Changes: [rectangular footprint](https://github.com/SeoJCalive/go2-local-navigation/pull/15), [critic-score experiment](https://github.com/SeoJCalive/go2-local-navigation/pull/16), [diagnostic defaults](https://github.com/SeoJCalive/go2-local-navigation/pull/17).

</details>

[Apache-2.0](LICENSE). Dependency and policy licenses follow their respective upstream projects.
