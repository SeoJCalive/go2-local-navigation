"""CDR replay, rectangular patches, rolling baselines and bounded storage."""
import base64
import copy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
from dwb_msgs.msg import CriticScore, LocalPlanEvaluation, TrajectoryScore
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Log
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).parent / "acceptance"))
from costmap_recording import CostmapRecording, apply_update


def grid():
    m = OccupancyGrid()
    m.header.frame_id = "odom"
    m.info.width, m.info.height, m.info.resolution = 4, 3, .05
    m.info.origin.orientation.w = 1.
    m.data = [0] * 12
    return m


def update():
    m = OccupancyGridUpdate()
    m.header.frame_id = "odom"
    m.header.stamp.sec = 2
    m.x, m.y, m.width, m.height = 1, 1, 2, 2
    m.data = [100, 99, 50, 0]
    return m


def node():
    return SimpleNamespace(
        create_subscription=lambda *a: a,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=123)))


def test_full_and_updates_replay_losslessly_with_raw_scan(tmp_path):
    latest = {}
    recorder = CostmapRecording(node(), tmp_path, latest)
    assert {s[1] for s in recorder.subscriptions} == {
        "/scan", "/evaluation", "/rosout", "/global_costmap/costmap", "/global_costmap/costmap_updates",
        "/local_costmap/costmap", "/local_costmap/costmap_updates"}
    recorder.update("local_costmap", update())  # No baseline yet: keep the raw event.
    original = grid()
    recorder.full("local_costmap", copy.deepcopy(original))
    recorder.update("local_costmap", update())
    assert list(latest["local_costmap"].data) == [0, 0, 0, 0, 0, 100, 99, 0, 0, 50, 0, 0]
    scan = LaserScan()
    scan.ranges = [1., math.inf, math.nan]
    scan.intensities = [2., 3., 4.]
    recorder.scan(scan)
    replay = None
    types = {"nav_msgs/msg/OccupancyGrid": OccupancyGrid,
             "map_msgs/msg/OccupancyGridUpdate": OccupancyGridUpdate,
             "sensor_msgs/msg/LaserScan": LaserScan}
    recorder.close()
    rows = [json.loads(line) for line in (tmp_path / "costmap_scan.cdr.jsonl").read_text().splitlines()]
    assert [row["sequence"] for row in rows] == list(range(4))
    for row in rows:
        m = deserialize_message(base64.b64decode(row["cdr"]), types[row["type"]])
        if isinstance(m, OccupancyGrid):
            replay = m
        elif isinstance(m, OccupancyGridUpdate) and replay is not None:
            apply_update(replay, m)
        elif isinstance(m, LaserScan):
            assert serialize_message(m) == serialize_message(scan)
    assert serialize_message(replay) == serialize_message(latest["local_costmap"])
    assert original.data != replay.data


def test_evaluation_preserves_candidate_velocity_and_critic_scores(tmp_path):
    recorder = CostmapRecording(node(), tmp_path, {})
    message = LocalPlanEvaluation()
    message.header.frame_id = "odom"
    message.header.stamp.sec = 7
    candidate = TrajectoryScore()
    candidate.traj.velocity.x = .25
    candidate.traj.velocity.theta = .5
    candidate.scores = [
        CriticScore(name="ObstacleFootprint", raw_score=123., scale=.01),
        CriticScore(name="PathDist", raw_score=2., scale=.025)]
    candidate.total = 1.28
    message.twists = [candidate]
    recorder.evaluation(message)
    receipt = recorder.close()
    row = json.loads((tmp_path / "costmap_scan.cdr.jsonl").read_text())
    replay = deserialize_message(base64.b64decode(row["cdr"]), LocalPlanEvaluation)
    assert serialize_message(replay) == serialize_message(message)
    assert row["stamp"] == [7, 0] and row["received_sim_ns"] == 123
    assert receipt["counts"] == {"/evaluation": 1}


def test_shim_log_preserves_decision_and_receipt_clock(tmp_path):
    recorder = CostmapRecording(node(), tmp_path, {})
    message = Log(name="controller_server", msg="Robot is at the new path's rough heading, passing to controller")
    message.stamp.sec = 5
    recorder.shim(message)
    recorder.shim(Log(name="controller_server", msg="Unrelated controller debug"))
    receipt = recorder.close()
    row = json.loads((tmp_path / "costmap_scan.cdr.jsonl").read_text())
    replay = deserialize_message(base64.b64decode(row["cdr"]), Log)
    assert replay == message
    assert row["received_sim_ns"] == 123 and row["stamp"] == [5, 0]
    assert receipt["counts"] == {"/rosout": 1}


def test_rolling_baseline_replaces_previous_grid(tmp_path):
    latest = {}
    recorder = CostmapRecording(node(), tmp_path, latest)
    recorder.full("local_costmap", grid())
    recorder.update("local_costmap", update())
    replacement = grid()
    replacement.info.origin.position.x = .05
    recorder.full("local_costmap", replacement)
    assert latest["local_costmap"] is replacement
    assert not any(replacement.data)
    recorder.close()


def test_box_recording_preserves_exact_transform_and_replays_marking(tmp_path):
    from box_evidence import box_evidence
    from geometry_msgs.msg import TransformStamped
    from saved_map import WORLD_MAP, map_pose
    calls = []
    def lookup(target, frame, stamp):
        calls.append((target, frame, stamp.nanoseconds))
        tf = TransformStamped()
        tf.transform.translation.x, tf.transform.translation.y = WORLD_MAP[1:]
        tf.transform.rotation.z = math.sin(WORLD_MAP[0]/2)
        tf.transform.rotation.w = math.cos(WORLD_MAP[0]/2)
        return tf
    recorder = CostmapRecording(node(), tmp_path, {},
                                transform_buffer=SimpleNamespace(lookup_transform=lookup))
    scan = LaserScan()
    scan.header.frame_id = "base"
    scan.header.stamp.sec = 2
    scan.angle_min = math.pi
    scan.range_min, scan.range_max = .05, 10.
    scan.ranges = [1.3]
    recorder.scan(scan)
    static = OccupancyGrid()
    static.header.frame_id = "map"
    static.header.stamp.sec = 2
    static.info.width, static.info.height, static.info.resolution = 40, 40, .05
    static.info.origin.position.x, static.info.origin.position.y = map_pose(-2.5, -1.1)[:2]
    static.info.origin.orientation.w = 1.
    static.data = [0]*1600
    for name in ("global_costmap", "local_costmap"):
        recorder.full(name, copy.deepcopy(static))
        patch = OccupancyGridUpdate()
        patch.header = static.header
        patch.x, patch.y, patch.width, patch.height = 23, 21, 1, 1
        patch.data = [100]
        recorder.update(name, patch)
    recorder.close()
    result = box_evidence(tmp_path, [static], [
        {"stamp": [3, 0], "poses": [map_pose(0, 0), map_pose(-1, .95),
                                    map_pose(-2.4, .95), map_pose(-5, 0)]}])
    assert result["criteria"] == {
        "box_marked_both_costmaps": True, "box_absent_static_map": True,
        "global_plans_avoid_box": True}
    assert calls == [("map", "base", 2000000000)]
    assert all(m["published_cost"] == 100 for m in result["marking"].values())
    static.data[21*40+23] = 100
    assert not box_evidence(tmp_path, [static], [])["criteria"]["box_absent_static_map"]


def test_budget_fails_before_partial_record_or_memory_update(tmp_path):
    latest = {}
    recorder = CostmapRecording(node(), tmp_path, latest, max_bytes=1)
    with pytest.raises(RuntimeError, match="budget exhausted"):
        recorder.full("local_costmap", grid())
    assert not latest
    recorder.scan(LaserScan())  # Teardown callback pumping must remain usable.
    receipt = recorder.close()
    assert receipt["bytes"] == 0 and receipt["exhausted"]
    assert (tmp_path / "costmap_scan.cdr.jsonl").stat().st_size == 0


@pytest.mark.parametrize("field,value", [("x", 4), ("y", 3), ("data", [100])])
def test_invalid_update_is_visible(field, value):
    m = update()
    setattr(m, field, value)
    with pytest.raises(ValueError):
        apply_update(grid(), m)
