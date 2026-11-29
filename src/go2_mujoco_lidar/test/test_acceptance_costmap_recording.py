"""CDR replay, rectangular patches, rolling baselines and bounded storage."""
import base64
import copy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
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
        "/scan", "/global_costmap/costmap", "/global_costmap/costmap_updates",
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
