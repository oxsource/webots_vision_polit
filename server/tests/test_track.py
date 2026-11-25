import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from track import Track, TrackEvaluator  # noqa: E402


class TrackTests(unittest.TestCase):
    def setUp(self):
        self.track = Track.load()

    def test_length_and_start_pose(self):
        expected = 2 * 70.0 + 2 * math.pi * 15.0
        self.assertAlmostEqual(self.track.length, expected, places=6)
        x, y, yaw, kappa = self.track.pose(15.0)
        self.assertAlmostEqual(x, -20.0, places=6)
        self.assertAlmostEqual(y, 15.0, places=6)
        self.assertAlmostEqual(yaw, 0.0, places=6)
        self.assertAlmostEqual(kappa, 0.0, places=6)

    def test_arc_curvature_and_heading(self):
        x, y, yaw, kappa = self.track.pose(70.0 + math.pi * 15.0 / 2.0)
        self.assertAlmostEqual(x, 35.0 + 15.0, places=5)
        self.assertAlmostEqual(y, 0.0, places=5)
        self.assertAlmostEqual(yaw, -math.pi / 2.0, places=5)
        self.assertAlmostEqual(kappa, -1.0 / 15.0, places=6)

    def test_locate_start_and_lateral_offset(self):
        samples = self.track.sample()
        fix = samples.locate(self.track.start_x, self.track.start_y)
        self.assertAlmostEqual(fix["e"], 0.0, places=6)
        self.assertAlmostEqual(fix["s"], 15.0, places=3)
        left = samples.locate(self.track.start_x, self.track.start_y + 0.5)
        self.assertAlmostEqual(left["e"], 0.5, places=6)
        right = samples.locate(self.track.start_x, self.track.start_y - 0.5)
        self.assertAlmostEqual(right["e"], -0.5, places=6)

    def test_scenery_config(self):
        scenery = self.track.scenery
        self.assertIn("road", scenery)
        self.assertIn("signs", scenery)
        self.assertGreaterEqual(len(scenery["signs"]), 1)
        self.assertTrue(scenery["parking"]["enabled"])
        self.assertGreaterEqual(scenery["parking"]["spaces"], 1)

    def test_evaluator_progress_and_lap(self):
        evaluator = TrackEvaluator(self.track)
        evaluator.update(self.track.start_x, self.track.start_y)
        evaluator.update(self.track.start_x + 10.0, self.track.start_y)
        summary = evaluator.summary()
        self.assertAlmostEqual(summary["distance_m"], 10.0, places=2)
        self.assertAlmostEqual(summary["laps"], 10.0 / self.track.length, places=3)

        step = 1.0
        s = 15.0
        while s < 15.0 + self.track.length + 1.0:
            x, y, _, _ = self.track.pose(s)
            evaluator.update(x, y)
            s += step
        summary = evaluator.summary()
        self.assertAlmostEqual(summary["laps"], 1.0, delta=0.02)
        self.assertAlmostEqual(summary["cross_track_abs_max"], 0.0, delta=0.02)

    def test_off_lane_threshold(self):
        evaluator = TrackEvaluator(self.track)
        x, y, _, _ = self.track.pose(20.0)
        evaluator.update(x, y + 1.2)
        summary = evaluator.summary()
        self.assertGreaterEqual(summary["off_lane_frames"], 1)
        self.assertGreater(summary["cross_track_abs_max"], 1.0)


if __name__ == "__main__":
    unittest.main()
