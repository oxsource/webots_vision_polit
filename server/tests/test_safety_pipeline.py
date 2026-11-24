import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from pipeline import Pipeline, TeleopCommand  # noqa: E402
from safety import clamp, rate_limit  # noqa: E402


class SafetyTests(unittest.TestCase):
    def test_clamp(self):
        self.assertEqual(clamp(5, 0, 3), 3)
        self.assertEqual(clamp(-5, 0, 3), 0)

    def test_rate_limit(self):
        self.assertAlmostEqual(rate_limit(0.0, 10.0, 1.0), 1.0)
        self.assertAlmostEqual(rate_limit(1.0, -1.0, 0.5), 0.5)
        with self.assertRaises(ValueError):
            rate_limit(0.0, 1.0, -1.0)


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = Pipeline(max_speed=15.0, max_steer=0.6, speed_limit=8.0)
        self.frame = np.zeros((48, 64, 3), dtype=np.uint8)

    def test_clamps_and_releases_brake(self):
        control = self.pipeline.step(
            self.frame, {"v": 1.0}, TeleopCommand(speed=20.0, steer=2.0, brake=1.0))
        self.assertEqual(control.speed, 8.0)
        self.assertEqual(control.steer, 0.6)
        self.assertEqual(control.brake, 0.0)
        self.assertEqual(control.mode, "auto")

    def test_stop_keeps_brake(self):
        control = self.pipeline.step(
            self.frame, {}, TeleopCommand(speed=0.0, steer=0.0, brake=1.0))
        self.assertEqual(control.speed, 0.0)
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.brake, 1.0)

    def test_no_frame_stops(self):
        control = self.pipeline.step(None, {}, TeleopCommand(speed=5.0))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.brake, 1.0)
        self.assertEqual(control.confidence, 0.0)


if __name__ == "__main__":
    unittest.main()
