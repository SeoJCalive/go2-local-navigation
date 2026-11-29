"""Safety stop, concurrent GT framing and delayed path regression contracts."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent / "acceptance"))
from safety_stop import stationary, post_stop_summary
from saved_map import truth_tail, attribute_path


def test_stop_cancels_then_zeros_and_holds_stationary_for_one_second(monkeypatch):
    from types import SimpleNamespace
    from safety_stop import SafetyStop, ACTIONS
    events = []
    response = SimpleNamespace(return_code=0, goals_canceling=[1])
    future = SimpleNamespace(done=lambda: True, exception=lambda: None,
                             result=lambda: response)
    class Client:
        def service_is_ready(self):
            return True
        def call_async(self, request):
            events.append("cancel")
            return future
    class Publisher:
        def publish(self, message):
            events.append("zero")
    class Node:
        def create_client(self, *args):
            return Client()
        def create_publisher(self, *args):
            return Publisher()
        def create_timer(self, period, callback):
            assert period == .02
            return callback
        def get_publishers_info_by_topic(self, topic):
            return []
        def get_name(self):
            return "go2_sim_acceptance"
    monkeypatch.setitem(sys.modules, "action_msgs.srv",
                        SimpleNamespace(CancelGoal=SimpleNamespace(Request=object)))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", SimpleNamespace(Twist=object))
    rows = [dict(sim_time=0., x=0., y=0., qw=1., qx=0., qy=0., qz=0.)]
    def pump():
        rows.append({**rows[-1], "sim_time": rows[-1]["sim_time"]+.05})
    receipt = SafetyStop(Node()).run(lambda: rows, pump)
    assert events[:len(ACTIONS)] == ["cancel"]*len(ACTIONS)
    assert events[len(ACTIONS)] == "zero"
    assert receipt["stationary_verified"]
    assert receipt["verified_sim_time"]-receipt["stationary_since_sim"] >= 1.
    assert len(receipt["cancellations"]) == len(ACTIONS)


def test_truth_tail_cut_first_and_incomplete_last_row(tmp_path):
    path = tmp_path / "truth.csv"
    header = b"epoch,sim_time,x,y,z,qw,qx,qy,qz\n"
    row = b"1234567890,0.4,0,0,0.3,1,0,0,0\n"
    data = header + row * 200
    path.write_bytes(data)
    # Starts at the comma after epoch: old reader attempted float('').
    size = len(data) - (len(header) + 10)
    assert truth_tail(path, size) == [dict(zip(header.decode().strip().split(","),
                                             map(float, row.decode().strip().split(","))))] * 199
    with path.open("ab") as stream:
        stream.write(b"1,2,3,4,5,6,7,8,")
    assert len(truth_tail(path, len(data)+100)) == 200
    with path.open("ab") as stream:
        stream.write(b"\n1,2,3,4,5,6,7,8,nope\n")
    assert len(truth_tail(path, len(data)+100)) == 200


def test_truth_tail_concurrent_split_appends(tmp_path):
    import threading
    path = tmp_path / "truth.csv"
    path.write_bytes(b"epoch,sim_time,x,y,z,qw,qx,qy,qz\n")
    partial, observed = threading.Event(), threading.Event()

    def append():
        with path.open("ab", buffering=0) as stream:
            for i in range(150):
                stream.write(f"1234567890,{i},0,0,0.3,1,0,0,".encode())
                partial.set()
                assert observed.wait(5)
                observed.clear()
                stream.write(b"0\n")
                partial.clear()
                assert observed.wait(5)
                observed.clear()

    worker = threading.Thread(target=append)
    worker.start()
    try:
        for i in range(150):
            assert partial.wait(5)
            rows = truth_tail(path)
            assert not rows or rows[-1]["sim_time"] == i-1
            observed.set()
            # The writer clears partial only after completing this row.
            while partial.is_set() and worker.is_alive():
                threading.Event().wait(.001)
            rows = truth_tail(path)
            assert rows[-1]["sim_time"] == i
            observed.set()
    finally:
        observed.set()
        worker.join(5)
    assert not worker.is_alive()


def test_gt_stationary_requires_linear_and_angular_speed():
    rows = [dict(sim_time=i*.05, x=0., y=0., qw=1., qx=0., qy=0., qz=0.)
            for i in range(30)]
    assert stationary(rows)
    assert not stationary([])
    assert not stationary([{**r, "x": r["sim_time"]*.031} for r in rows])
    import math
    assert not stationary([{**r, "qw": math.cos(r["sim_time"]*.11/2),
                            "qz": math.sin(r["sim_time"]*.11/2)} for r in rows])


def test_post_alert_uses_all_physics_frames_and_both_bounds():
    start = {"sim_time": 2., "x": 0., "y": 0.}
    physics = [{"sim_time": 1, "x": 0, "y": 0, "min_clearance_m": .001},
               {"sim_time": 2, "x": 0, "y": 0, "min_clearance_m": .10},
               {"sim_time": 3, "x": .09, "y": 0, "min_clearance_m": .06}]
    result = post_stop_summary(physics, start, True)
    assert result["passed"] and result["frames"] == 2
    assert result["max_displacement_m"] == .09
    assert result["min_clearance_m"] == .06
    assert not post_stop_summary(physics, start, False)["passed"]
    assert not post_stop_summary([], start, True)["passed"]
    physics[-1]["x"] = .101
    assert not post_stop_summary(physics, start, True)["passed"]
    physics[-1]["x"], physics[-1]["min_clearance_m"] = .09, .049
    assert not post_stop_summary(physics, start, True)["passed"]
    # Motion after the next goal resumes is outside the completed stop episode.
    assert post_stop_summary(physics, start, True, 2)["passed"]


def test_delayed_r03_path_not_attributed_to_x04():
    windows = [{"id": "R03", "kind": "positive", "map_goal": [0., 0.],
                "start_sim_ns": 550000000000, "end_sim_ns": 560500000000},
               {"id": "X04", "kind": "negative", "map_goal": [5.9, 2.08],
                "start_sim_ns": 560550000000, "end_sim_ns": 562000000000}]
    path = {"stamp": [560, 384000000], "received_sim_ns": 560554819410,
            "frame": "map", "poses": [[.1, 0., 0.], [0., 0., 0.]]}
    row = attribute_path(path, windows)
    assert row["goal_id"] == "R03" and row["attribution_valid"]
    assert not [p for p in [row] if p["goal_id"] == "X04"]
    current = {**path, "stamp": [561, 0], "received_sim_ns": 561001000000,
               "poses": [[5.9, 2.08, 0.]]}
    assert attribute_path(current, windows)["goal_id"] == "X04"
    assert attribute_path(current, windows)["attribution_valid"]
    for invalid in ({**current, "stamp": [0, 0]},
                    {**current, "stamp": [560, 520000000]},
                    {**current, "poses": [[0., 0., 0.]]}):
        assert not attribute_path(invalid, windows)["attribution_valid"]


@pytest.mark.parametrize("offset,endpoint,valid", [
    (0, [4.298595638999242, -.29965656064137597], True),
    (1, [4.298595638999242, -.29965656064137597], False),
    (0, [2., 2.], False),
])
def test_previous_goal_endpoint_only_at_exact_switch(offset, endpoint, valid):
    # Run-2 row 160 (zero-based): goal 4 plan shares goal 5's start clock tick.
    windows = [
        dict(id="4", kind="positive", start_sim_ns=136696000000,
             end_sim_ns=172718000000, map_goal=[4.298595638999242, -.29965656064137597]),
        dict(id="5", kind="positive", start_sim_ns=172718000000,
             map_goal=[-.0014251051562314404, .000045958254625307515]),
    ]
    path = dict(stamp=[172, 718000000+offset], frame="map",
                received_steady_ns=6055348387858321, received_sim_ns=172718000000,
                poses=[[4.3100001832842825, -.35999991580843904, 0.],
                       [4.3100001832842825, -.309999915063381, 0.],
                       [*endpoint, -3.141523472104602]])
    row = attribute_path(path, windows)
    assert row["attribution_valid"] is valid
    assert row["boundary_previous_goal"] is valid
    assert row["goal_id"] == ("4" if valid else "5")
