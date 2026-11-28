"""Independent analytic oracles for preregistered ideal-base measurements."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / "acceptance"))
from kinematic_probe import (CASES, KinematicProbe, interpolate, summarize,
                             tracking, zero_drift)


def rows(vx=0., vy=0., wz=0.):
    answer = []
    for i in range(161):
        t = i*.05
        x = vx*t if wz == 0 else (vx*math.sin(wz*t)+vy*(math.cos(wz*t)-1))/wz
        y = vy*t if wz == 0 else (vx*(1-math.cos(wz*t))+vy*math.sin(wz*t))/wz
        answer.append(dict(sim_time=t, x=x, y=y, z=.3, qw=math.cos(wz*t/2),
                           qx=0., qy=0., qz=math.sin(wz*t/2)))
    return answer


def test_all_requested_steps_and_arc_use_gt_body_velocity():
    assert len(CASES) == 10
    for name, command in CASES.items():
        if name != "wall":
            measured = tracking(rows(*command), command, 4., 8.)
            assert measured["passed"]
            assert max(e for e in measured["relative_errors"] if e is not None) < .0001
    assert not tracking(rows(.094), (.1, 0., 0.), 4., 8.)["passed"]
    assert not tracking([], (.1, 0., 0.), 4., 8.)["passed"]
    assert not tracking(rows(.1), (.1, 0., 0.), 7., 8.)["passed"]


def test_zero_bounds_and_missing_receipts_fail_closed():
    assert zero_drift(rows(), 0., 8.)["passed"]
    assert not zero_drift(rows(.0002), 0., 8.)["passed"]
    assert not zero_drift(rows(wz=.0002), 0., 8.)["passed"]
    assert not summarize({}, rows())["passed"]


def test_equal_stamp_and_wrapped_yaw_interpolation():
    a, b = [0., 0., 0., .3, 3.1], [1., 2., 4., .3, -3.1]
    assert interpolate([a, b], 0.) == a
    assert interpolate([a, b], 1.) == b
    middle = interpolate([a, b], .5)
    assert middle[1:4] == [1., 2., .3]
    assert math.isclose(middle[4], math.pi)
    assert interpolate([a, b], -1.) is None


def test_cloud_surface_oracle_handles_rotated_box_cylinder_and_ground():
    distance = KinematicProbe.surface_distance
    assert distance([1., 0., 0.], ("box", [0., 0., 0.], [1., .5, .5], 0.)) == 0
    assert distance([0., 2., 0.], ("box", [0., 0., 0.], [1., .5, .5], math.pi/2)) == 1
    assert distance([.3, 0., .5], ("cylinder", [0., 0., .5], [.3, .5], 0.)) == 0
    assert distance([1., 2., .1], ("plane", [0., 0., 0.], [10., 10., .1], 0.)) == .1
