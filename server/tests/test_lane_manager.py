import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from decision.lanes import LaneManager  # noqa: E402
from perception.lanes import LaneObservation  # noqa: E402


def lane(valid=True, e=0.0, psi=0.0, confidence=0.9):
    return LaneObservation(valid=valid, e=e, psi=psi, kappa=0.0,
                           confidence=confidence, reference_x=7.0)


class LaneManagerTests(unittest.TestCase):
    def test_ego_lane_when_no_avoidance(self):
        manager = LaneManager()
        selection = manager.select(lane(), None, False, 0.0, 3.5)
        self.assertIsNone(selection.reason)
        self.assertEqual(selection.path_offset, 0.0)
        self.assertFalse(selection.handover)

    def test_invalid_ego_lane_reports_lost(self):
        manager = LaneManager()
        selection = manager.select(
            lane(valid=False, confidence=0.3), None, False, 0.0, 3.5)
        self.assertEqual(selection.reason, "lane_lost")
        self.assertAlmostEqual(selection.confidence, 0.3)

    def test_active_avoidance_uses_target_lane_offset(self):
        manager = LaneManager()
        started, ended = manager.on_avoidance(True)
        self.assertTrue(started)
        self.assertFalse(ended)
        target = lane(e=-3.5)
        selection = manager.select(lane(), target, True, 2.0, 3.5)
        self.assertIsNone(selection.reason)
        self.assertIs(selection.lane, target)
        self.assertAlmostEqual(selection.path_offset, 2.0 - 3.5)

    def test_active_avoidance_without_target_lane_stops(self):
        manager = LaneManager()
        manager.on_avoidance(True)
        selection = manager.select(lane(), None, True, 3.5, 3.5)
        self.assertEqual(selection.reason, "target_lane_lost")
        self.assertEqual(selection.confidence, 0.0)

    def test_handover_keeps_target_lane_until_ego_is_stable(self):
        manager = LaneManager()
        manager.on_avoidance(True)
        manager.select(lane(), lane(e=-3.5), True, 3.5, 3.5)
        _, ended = manager.on_avoidance(False)
        self.assertTrue(ended)
        target = lane(e=-3.5)
        selection = manager.select(lane(), target, False, 0.0, 3.5)
        self.assertTrue(selection.handover)
        self.assertIs(selection.lane, target)
        self.assertAlmostEqual(selection.path_offset, -3.5)
        for _ in range(manager.handover_frames - 2):
            selection = manager.select(lane(), target, False, 0.0, 3.5)
            self.assertTrue(selection.handover)
        selection = manager.select(lane(), target, False, 0.0, 3.5)
        self.assertFalse(selection.handover)
        self.assertEqual(selection.path_offset, 0.0)
        self.assertIs(selection.lane.valid, True)

    def test_handover_counter_resets_on_bad_ego_frame(self):
        manager = LaneManager()
        manager.on_avoidance(True)
        manager.select(lane(), lane(e=-3.5), True, 3.5, 3.5)
        manager.on_avoidance(False)
        target = lane(e=-3.5)
        for _ in range(manager.handover_frames - 2):
            manager.select(lane(), target, False, 0.0, 3.5)
        manager.select(lane(e=1.2), target, False, 0.0, 3.5)
        for _ in range(manager.handover_frames - 1):
            selection = manager.select(lane(), target, False, 0.0, 3.5)
            self.assertTrue(selection.handover)
        selection = manager.select(lane(), target, False, 0.0, 3.5)
        self.assertFalse(selection.handover)

    def test_handover_clears_when_target_lane_drops(self):
        manager = LaneManager()
        manager.on_avoidance(True)
        manager.select(lane(), lane(e=-3.5), True, 3.5, 3.5)
        manager.on_avoidance(False)
        selection = manager.select(lane(), None, False, 0.0, 3.5)
        self.assertIsNone(selection.reason)
        self.assertFalse(manager.handover)
        self.assertIs(selection.lane.valid, True)

    def test_handover_without_any_lane_reports_lost(self):
        manager = LaneManager()
        manager.on_avoidance(True)
        manager.on_avoidance(False)
        selection = manager.select(
            lane(valid=False, confidence=0.2), None, False, 0.0, 3.5)
        self.assertEqual(selection.reason, "lane_lost")
        self.assertAlmostEqual(selection.confidence, 0.2)


if __name__ == "__main__":
    unittest.main()
