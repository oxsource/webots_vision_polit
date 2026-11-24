import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import CameraModel, GroundBEV, LaneDetector  # noqa: E402


def straight_points(center=0.0, s_min=6.8, s_max=9.5, count=40):
    s = np.linspace(s_min, s_max, count)
    left = np.column_stack([s, np.full_like(s, center + 2.0)])
    right = np.column_stack([s, np.full_like(s, center - 2.0)])
    return left, right


class CameraModelTests(unittest.TestCase):
    def setUp(self):
        self.model = CameraModel()

    def test_projection_orientation(self):
        u_left, v_left = self.model.project(7.0, 2.0)
        u_right, v_right = self.model.project(7.0, -2.0)
        self.assertLess(u_left, self.model.cx)      # +Y is image left
        self.assertGreater(u_right, self.model.cx)  # -Y is image right
        self.assertAlmostEqual(v_left, v_right, places=6)
        self.assertGreater(v_left, self.model.cy)

    def test_projection_forward_monotonic(self):
        v_near = self.model.project(7.0, 0.0)[1]
        v_far = self.model.project(20.0, 0.0)[1]
        self.assertGreater(v_near, v_far)
        self.assertGreater(v_far, 0.0)
        self.assertLess(v_far, self.model.cy)


class BEVTests(unittest.TestCase):
    def setUp(self):
        self.bev = GroundBEV(CameraModel())

    def test_roundtrip_mapping(self):
        self.assertAlmostEqual(self.bev.s_of(self.bev.row_of(6.8)), 6.8, places=5)
        self.assertAlmostEqual(self.bev.y_of(self.bev.col_of(2.0)), 2.0, places=5)
        self.assertEqual(self.bev.valid_mask().shape, (self.bev.rows, self.bev.cols))


class LaneFitTests(unittest.TestCase):
    def make_detector(self):
        return LaneDetector(CameraModel(), draw_debug=False)

    def stats(self, count):
        return {"rows": 90, "both": count, "left": count, "right": count}

    def test_straight_centered(self):
        left, right = straight_points(0.0)
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(left)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, places=2)
        self.assertAlmostEqual(obs.psi, 0.0, places=3)
        self.assertAlmostEqual(obs.kappa, 0.0, places=3)
        self.assertGreater(obs.confidence, 0.8)
        self.assertAlmostEqual(obs.debug["width"], 4.0, places=2)

    def test_straight_offset(self):
        left, right = straight_points(0.45)
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(left)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.45, places=2)
        self.assertAlmostEqual(obs.y_at(10.0), 0.45, places=2)

    def test_left_curve(self):
        radius = 15.0
        s = np.linspace(6.8, 9.5, 50)
        center = radius - np.sqrt(radius ** 2 - s ** 2)
        left = np.column_stack([s, center + 2.0])
        right = np.column_stack([s, center - 2.0])
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(s)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 15.0 - math.sqrt(225.0 - 49.0), delta=0.05)
        self.assertAlmostEqual(obs.psi, math.atan(7.0 / math.sqrt(225.0 - 49.0)),
                               delta=0.02)
        self.assertAlmostEqual(obs.kappa, 1.0 / radius, delta=0.02)
        self.assertGreater(obs.confidence, 0.6)

    def test_single_line_infers_center(self):
        left, _ = straight_points(0.5)
        obs = self.make_detector()._fit(
            left.tolist(), [], {"rows": 90, "both": 0, "left": len(left), "right": 0},
            0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.5, places=2)
        self.assertLess(obs.confidence, 0.8)

    def test_no_lines_invalid(self):
        obs = self.make_detector()._fit(
            [], [], {"rows": 90, "both": 0, "left": 0, "right": 0}, 0.0)
        self.assertFalse(obs.valid)
        self.assertEqual(obs.confidence, 0.0)


class LaneTrackTests(unittest.TestCase):
    def test_row_tracking_on_synthetic_mask(self):
        detector = LaneDetector(CameraModel(), draw_debug=False)
        bev = detector.bev
        mask = np.zeros((bev.rows, bev.cols), np.uint8)
        r_near = int(round(bev.row_of(6.8)))
        r_far = int(round(bev.row_of(9.5)))
        for row in range(r_far, r_near):
            for y in (2.0, -2.0):
                mask[row, int(round(bev.col_of(y)))] = 255
        left, right, stats = detector._track(mask)
        self.assertGreaterEqual(len(left), 20)
        self.assertGreaterEqual(len(right), 20)
        obs = detector._fit(left, right, stats, 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, delta=0.08)
        self.assertGreater(obs.confidence, 0.7)


if __name__ == "__main__":
    unittest.main()
