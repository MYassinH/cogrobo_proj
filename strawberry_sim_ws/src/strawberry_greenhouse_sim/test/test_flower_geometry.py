"""Check the frame chain and signed flower geometry without a running robot."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from flower_geometry import (Transform, approach_point, compose,
                             distances_ee_to_flower, inverse, rotate)


class FlowerGeometryTest(unittest.TestCase):
    def assert_vector_close(self, actual, expected):
        for got, want in zip(actual, expected):
            self.assertAlmostEqual(got, want, places=9)

    def test_camera_base_tool_flower_chain(self):
        half = math.sqrt(0.5)
        camera_from_base = Transform((1.0, 2.0, 0.3), (0, 0, half, half))
        base_from_ee = Transform((0.5, -0.2, 0.1), (half, 0, 0, half))
        base_from_flower = Transform((0.8, 0.1, 0.2), (0, half, 0, half))
        camera_from_flower = compose(camera_from_base, base_from_flower)
        camera_from_ee = compose(camera_from_base, base_from_ee)
        ee_from_flower = compose(inverse(camera_from_ee), camera_from_flower)
        expected = compose(inverse(base_from_ee), base_from_flower)
        self.assert_vector_close(ee_from_flower.translation, expected.translation)
        self.assert_vector_close(rotate(ee_from_flower.rotation, (0, 0, 1)),
                                 rotate(expected.rotation, (0, 0, 1)))
        self.assert_vector_close(compose(camera_from_ee, ee_from_flower).translation,
                                 camera_from_flower.translation)

    def test_signed_standoff_lateral_error_and_target(self):
        flower = Transform((0.03, 0.04, -0.2), (0, 0, 0, 1))
        euclidean, axial, lateral = distances_ee_to_flower(flower)
        self.assertAlmostEqual(euclidean, math.sqrt(0.2 ** 2 + 0.05 ** 2))
        self.assertAlmostEqual(axial, 0.2)
        self.assertAlmostEqual(lateral, 0.05)
        self.assert_vector_close(approach_point(flower, 0.12), (0.03, 0.04, -0.08))

    def test_invalid_pose_is_rejected(self):
        with self.assertRaises(ValueError):
            Transform((float("nan"), 0, 0), (0, 0, 0, 1))
        with self.assertRaises(ValueError):
            Transform((0, 0, 0), (0, 0, 0, 0))
        with self.assertRaises(ValueError):
            approach_point(Transform((0, 0, 0), (0, 0, 0, 1)), -0.1)


if __name__ == "__main__":
    unittest.main()
