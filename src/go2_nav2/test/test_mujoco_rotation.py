"""Check sim rotation settings against D01 response and Humble 1.1.20 semantics.

The measured negative response needs more than 0.3 rad/s; both signs respond at
0.5. Configuration checks protect that contract; real qpos heading convergence
and collision handling are covered by the separate isolated acceptance run.
BT action RPC waits must also cover the controller's cancel polling cycle;
the acceptance run checks actual scheduling, not just this budget.
The source-height check protects the pinned MJCF's base-plane scan contract.
"""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def test_shim_reaches_responsive_band_in_one_control_cycle():
    params = yaml.safe_load(
        (Path(__file__).parents[1] / "config/nav2_mujoco.yaml").read_text()
    )["controller_server"]["ros__parameters"]
    controller = params["FollowPath"]
    goal = params["general_goal_checker"]
    assert controller["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    assert controller["primary_controller"] == "dwb_core::DWBLocalPlanner"
    assert controller["rotate_to_goal_heading"]
    floor = controller["rotate_to_heading_angular_vel"]
    assert 0.5 <= floor <= controller["max_vel_theta"]
    # The installed shim clamps desired speed to odom +/- acceleration/frequency.
    assert (controller["max_angular_accel"] / params["controller_frequency"]
            >= controller["max_vel_theta"] + floor)
    # At 10 Hz even commanded (faster than measured) rotation crosses less than
    # half the two-sided goal window, so the checker can stop before reversal.
    assert floor / params["controller_frequency"] < goal["yaw_goal_tolerance"]
    assert controller["angular_disengage_threshold"] < controller["angular_dist_threshold"]
    assert controller["xy_goal_tolerance"] == goal["xy_goal_tolerance"]
    # XYThetaIterator's minimum-speed rejection combines XY and theta with AND.
    assert controller["min_vel_x"] == 0.0
    assert controller["min_speed_xy"] == 0.20 < controller["max_vel_x"]
    assert controller["min_speed_theta"] >= floor
    # Measured worst-sign response, rather than candidate command, clears progress.
    progress = params["progress_checker"]
    assert 0.362 * progress["movement_time_allowance"] > progress["required_movement_angle"]


def test_bt_action_deadline_covers_control_cycle():
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/nav2_mujoco.yaml").read_text()
    )
    controller = config["controller_server"]["ros__parameters"]
    bt = config["bt_navigator"]["ros__parameters"]
    # ControllerServer checks cancellation once per WallRate cycle. The BT wait
    # must outlast that cycle before allowing for transport/scheduling overhead.
    required_seconds = 1 / controller["controller_frequency"]
    assert bt["default_server_timeout"] / 1000 > required_seconds


def test_both_costmaps_and_dwb_use_nominal_policy_rectangle():
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/nav2_mujoco.yaml").read_text())
    expected = [[.340000, .194731], [-.383688, .194731],
                [-.383688, -.194731], [.340000, -.194731]]
    for name in ("global_costmap", "local_costmap"):
        costmap = config[name][name]["ros__parameters"]
        assert "robot_radius" not in costmap
        assert yaml.safe_load(costmap["footprint"]) == expected
        assert costmap["footprint_padding"] == .05
        assert costmap["inflation_layer"]["inflation_radius"] == .65
        assert costmap["inflation_layer"]["cost_scaling_factor"] == 3.0
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["critics"] == [
        "RotateToGoal", "Oscillation", "BaseObstacle", "ObstacleFootprint",
        "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
    assert controller["ObstacleFootprint.scale"] == 0.2
    assert controller["publish_evaluation"] is False


def test_source_height_covers_nominal_base_plane_and_rejects_ground():
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/nav2_mujoco.yaml").read_text())
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    source = local["obstacle_layer"]["scan"]
    model = ET.parse(Path(os.environ["UNITREE_MUJOCO_ROOT"]) / "unitree_robots/go2/go2.xml")
    base = model.find("./worldbody/body[@name='base_link']")
    nominal_z = float(base.get("pos").split()[2])
    assert local["global_frame"] == "odom"
    assert local["robot_base_frame"] == "base"
    assert source["min_obstacle_height"] >= local["resolution"] > 0.
    assert source["min_obstacle_height"] < .322 < nominal_z
    assert source["max_obstacle_height"] >= nominal_z + local["resolution"]
    assert source["marking"] and source["clearing"]
    global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_map["plugins"] == ["static_layer", "obstacle_layer", "inflation_layer"]
    assert global_map["obstacle_layer"] == local["obstacle_layer"]
    assert source["obstacle_max_range"] == 2.5
    assert source["raytrace_max_range"] == 3.0
    tree = ET.parse(Path(__file__).parents[1] /
                    "behavior_trees/navigate_to_pose_shadow.xml")
    assert tree.find(".//RateController").get("hz") == "1.0"
