"""Independent analytic oracles for preregistered ideal-base measurements."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / "acceptance"))
from kinematic_probe import (CASES, WALL_CASES, WALL_GEOM, KinematicProbe, interpolate,
                             summarize, tracking, wall_summary, zero_drift)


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
    assert len(CASES) == 11
    for name, command in CASES.items():
        if name not in WALL_CASES:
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


def test_cloud_self_returns_and_ground_are_excluded_before_wall_gate():
    geoms = [("box", [2., 0., .75], [.05, 2., .75], 0.),
             ("plane", [0., 0., 0.], [10., 10., .1], 0.)]
    base = [0., 0., 0., .3, 0.]
    points = [[.2, .15, .25], [-.46, .46, .1], [1., 1., 0.],
              [1.95, -.5, .3], [1.95, .5, .6]]
    result = KinematicProbe.world_consistency(points, base, geoms)
    assert result["passed"]
    assert result["cloud_self_excluded"] == 2
    assert result["cloud_ground_excluded"] == 1
    assert result["cloud_wall_points"] == 2
    assert result["cloud_world_surface_max_m"] < 1e-12
    assert not KinematicProbe.world_consistency(points[:3], base, geoms)["passed"]


def test_shifted_wall_cloud_fails_unchanged_residual_threshold():
    geoms = [("box", [2., 0., .75], [.05, 2., .75], 0.)]
    base = [0., 0., 0., .3, math.pi/2]
    correct = [[1.95, y, .3] for y in (-1., 0., 1.)]
    assert KinematicProbe.world_consistency(correct, base, geoms)["passed"]
    shifted = [[x-.1, y, z] for x, y, z in correct]
    result = KinematicProbe.world_consistency(shifted, base, geoms)
    assert not result["passed"]
    assert math.isclose(result["cloud_world_surface_max_m"], .1)


def test_wall_requires_partition_positive_signed_distance_and_bounded_stop():
    row = dict(sim_time="1", x="0", y="-1.9", min_clearance_m=".099",
               wall_geom=WALL_GEOM, world_geom_name=WALL_GEOM,
               wall_signed_distance_m=".12", kinematic_blocked="0")
    receipt = dict(approach_start=0., wall_detection={"first_native_row": row.copy()})
    assert wall_summary(receipt, [row], [])["passed"]
    receipt["wall_detection"]["first_native_row"]["world_geom_name"] = "pillar_central"
    assert not wall_summary(receipt, [row], [])["passed"]
    receipt["wall_detection"]["first_native_row"]["world_geom_name"] = WALL_GEOM
    row["wall_signed_distance_m"] = "-.001"
    assert not wall_summary(receipt, [row], [])["passed"]
    row["wall_signed_distance_m"] = ".12"
    row["x"] = ".101"
    assert not wall_summary(receipt, [row], [])["passed"]
    row["x"] = "0"
    contacts = [dict(world_geom=WALL_GEOM, distance="-.001", sim_time="1")]
    assert not wall_summary(receipt, [row], contacts)["passed"]
    row["kinematic_blocked"] = "1"
    assert wall_summary(receipt, [row], contacts)["contact_latch_consistent"]
