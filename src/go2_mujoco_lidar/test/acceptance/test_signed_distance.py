"""Hand-computed obstacle SDF points; no simulator or physics integration."""
import unittest
import numpy as np
from signed_distance import BOX, CYLINDER, Instrument, obstacle_sdf


class ObstacleSdfTest(unittest.TestCase):
    def test_box(self):
        points = np.array([[0, 0, 0], [.5, 0, 0], [1, 0, 0], [2, 1, 0],
                           [2, 2, 0], [2, 2, 2]], dtype=float)
        np.testing.assert_allclose(obstacle_sdf(points, BOX, np.ones(3)),
                                   [-1, -.5, 0, 1, np.sqrt(2), np.sqrt(3)],
                                   atol=1e-15)

    def test_cylinder(self):
        points = np.array([[0, 0, 0], [.5, 0, 0], [1, 0, 0], [0, 0, 2],
                           [1, 0, 2], [2, 0, 3], [0, 0, 3]], dtype=float)
        np.testing.assert_allclose(obstacle_sdf(points, CYLINDER, np.array([1, 2, 0])),
                                   [-1, -.5, 0, 0, 0, np.sqrt(2), 1],
                                   atol=1e-15)

    def test_oriented_world_frame(self):
        # A wall's local X axis points world -Y: .3 m above its face.
        kinds = np.array([BOX, 2], dtype=np.int32)
        sizes = np.array([[1, 2, 3], [.1, 0, 0]], dtype=float)
        xyz = np.array([[4, 5, 6], [4, 3.6, 6]], dtype=float)
        rot = np.array([[[0, 1, 0], [-1, 0, 0], [0, 0, 1]], np.eye(3)])
        value, nearest, sampled, bound = Instrument(kinds.tobytes(), sizes.tobytes()).distance(
            xyz.tobytes(), rot.tobytes(), 0, (1,))
        self.assertAlmostEqual(value, .3)
        self.assertEqual((nearest, bound), (1, 0.))
        self.assertAlmostEqual(sampled, .3)

    def test_unsupported(self):
        with self.assertRaises(ValueError):
            obstacle_sdf(np.zeros((1, 3)), 0, np.ones(3))

    def test_cylinder_axis_from_geom_frame(self):
        kinds = np.array([CYLINDER, 2], dtype=np.int32)
        sizes = np.array([[1, 2, 0], [.1, 0, 0]], dtype=float)
        xyz = np.array([[0, 0, 0], [2.4, 0, 0]], dtype=float)
        rotations = np.array([[[0, 0, 1], [0, 1, 0], [-1, 0, 0]], np.eye(3)])
        value, _, _, bound = Instrument(kinds.tobytes(), sizes.tobytes()).distance(
            xyz.tobytes(), rotations.tobytes(), 0, (1,))
        self.assertAlmostEqual(value, .3)
        self.assertEqual(bound, 0.)

    def test_contained_obstacle(self):
        kinds = np.array([CYLINDER, BOX], dtype=np.int32)
        sizes = np.array([[.01, .01, 0], [1, 1, 1]], dtype=float)
        xyz = np.array([[.123, .234, .345], [0, 0, 0]], dtype=float)
        rotations = np.array([np.eye(3), np.eye(3)])
        value, _, _, _ = Instrument(kinds.tobytes(), sizes.tobytes()).distance(
            xyz.tobytes(), rotations.tobytes(), 0, (1,))
        self.assertLess(value, 0.)


if __name__ == "__main__":
    unittest.main()
