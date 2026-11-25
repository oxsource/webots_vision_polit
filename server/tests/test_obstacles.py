import json
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import CameraModel, GroundBEV, LaneObservation  # noqa: E402
from perception.obstacles import (  # noqa: E402
    ObstacleDetector, nearest_in_path, obstacle_in_path, obstacle_speed_limit,
)


def obstacle_config():
    return json.loads(
        (ROOT / "server" / "config.json").read_text(encoding="utf-8")
    )["obstacle"]


def paint_ground_object(image, camera, forward, lateral, width_m, height_m,
                        color):
    """Paint a coloured object whose bottom centre is on the ground."""
    u, v = camera.project(forward, lateral)
    width_px = max(2, int(round(width_m * camera.fx / forward)))
    height_px = max(2, int(round(height_m * camera.fx / forward)))
    x0 = max(0, int(round(u)) - width_px // 2)
    y1 = min(camera.height, int(round(v)))
    y0 = max(0, y1 - height_px)
    image[y0:y1, x0:x0 + width_px] = color


class ObstacleDetectorTests(unittest.TestCase):
    def setUp(self):
        self.camera = CameraModel()
        self.bev = GroundBEV(self.camera)
        self.image = np.full(
            (self.camera.height, self.camera.width, 3), 70, dtype=np.uint8)
        # Orange cone at 18 m in the ego lane (bottom on the ground).
        paint_ground_object(
            self.image, self.camera, 18.0, 0.0, 0.5, 0.7, (0, 128, 255))
        # Blue car at 20 m in the adjacent lane.
        paint_ground_object(
            self.image, self.camera, 20.0, 3.5, 1.8, 1.2, (200, 80, 20))
        self.detector = ObstacleDetector(
            self.camera, obstacle_config(), bev=self.bev)

    def test_detects_cone_and_car_with_ground_range(self):
        observations = self.detector.detect_image(self.image, 0.0)
        by_kind = {obs.kind: obs for obs in observations}
        self.assertIn("cone", by_kind)
        self.assertIn("car", by_kind)
        self.assertAlmostEqual(by_kind["cone"].forward, 18.0, delta=0.3)
        self.assertAlmostEqual(by_kind["car"].forward, 20.0, delta=0.5)
        self.assertAlmostEqual(by_kind["cone"].lateral, 0.0, delta=0.2)
        self.assertAlmostEqual(by_kind["car"].lateral, 3.5, delta=0.2)
        self.assertGreater(by_kind["cone"].confidence, 0.5)
        self.assertGreater(by_kind["car"].confidence, 0.5)

    def test_path_gate_keeps_ego_lane_only(self):
        observations = self.detector.detect_image(self.image, 0.0)
        by_kind = {obs.kind: obs for obs in observations}
        lane = LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                               confidence=0.9, reference_x=7.0)
        self.assertTrue(obstacle_in_path(by_kind["cone"], lane, 3.5, 0.25))
        self.assertFalse(obstacle_in_path(by_kind["car"], lane, 3.5, 0.25))
        nearest = nearest_in_path(observations, lane, 3.5, 0.25)
        self.assertIsNotNone(nearest)
        self.assertEqual(nearest.kind, "cone")

    def test_speed_limit_decreases_with_distance(self):
        cone = next(obs for obs in self.detector.detect_image(self.image, 0.0)
                    if obs.kind == "cone")
        cone.forward = 10.0
        self.assertAlmostEqual(obstacle_speed_limit(cone, 8.0, 3.0), 3.464,
                               delta=0.01)
        cone.forward = 20.0
        self.assertAlmostEqual(obstacle_speed_limit(cone, 8.0, 3.0), 8.485,
                               delta=0.01)
        cone.forward = 8.0
        self.assertEqual(obstacle_speed_limit(cone, 8.0, 3.0), 0.0)


if __name__ == "__main__":
    unittest.main()
