"""Protect the simulation scan's odom-height contract against the pinned MJCF.

This config check complements costmap_probe.py's real scan/costmap regression;
passing the check alone does not prove obstacle marking or physical suitability.
"""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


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
    # This configuration has no global scan source with the same defect.
    assert config["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] == [
        "static_layer", "inflation_layer"]
