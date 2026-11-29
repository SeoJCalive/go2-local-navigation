"""Analytic obstacle, empty-space and self-return controls for the live probe."""
import math
from pathlib import Path
import sys

from geometry_msgs.msg import Transform
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).parent / "acceptance"))
from costmap_probe import evaluate, scan_points


def fixture():
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 60
    grid.info.resolution = .05
    grid.info.origin.position.x = grid.info.origin.position.y = -1.5
    grid.data = [0] * 3600
    points = [[1.45 + .3 * math.cos(a), 1.05 + .3 * math.sin(a), .32]
              for a in (2., 2.2, 2.4, 2.6, 2.8, 3.)]
    for x, y, _ in points:
        i, j = int((x + 1.5) / .05), int((y + 1.5) / .05)
        grid.data[j * 60 + i] = 100
    return grid, points


def measured(grid, points):
    return evaluate(grid, points, [1.45, 1.05, .75, .75], .3, [0., 0.])


def test_obstacle_scan_and_grid_must_agree():
    grid, points = fixture()
    assert measured(grid, points)["passed"]
    grid.data = [0] * 3600
    result = measured(grid, points)
    assert result["checks"]["scan_hits_known_obstacle"]
    assert not result["checks"]["lethal_at_known_obstacle"]
    assert not result["passed"]


def test_false_obstacle_free_patch_footprint_ground_and_self_controls():
    grid, points = fixture()
    grid.data[30 * 60 + 20] = 100  # Known empty patch at (-.475, .025).
    result = measured(grid, points)
    assert not result["checks"]["no_false_lethal_cells"]
    assert not result["checks"]["free_space_unmarked"]
    grid, points = fixture()
    grid.data[30 * 60 + 30] = 99
    assert not measured(grid, points)["checks"]["own_footprint_unmarked"]
    assert not measured(grid, points + [[1., 0., 0.]])["checks"]["scan_excludes_ground"]
    assert not measured(grid, points + [[.1, 0., .32]])["checks"]["scan_excludes_self"]


def test_scan_projection_uses_header_frame_height_and_rotation():
    scan = LaserScan()
    scan.range_min, scan.range_max = .25, 5.
    scan.ranges = [1., math.inf]
    transform = Transform()
    transform.rotation.z = math.sin(math.pi / 4)
    transform.rotation.w = math.cos(math.pi / 4)
    transform.translation.z = .32
    points = scan_points(scan, transform)
    assert len(points) == 1
    assert abs(points[0][0]) < 1e-12
    assert abs(points[0][1] - 1.) < 1e-12
    assert points[0][2] == .32
