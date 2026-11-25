import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from following import LeadFollower  # noqa: E402
from perception.lanes import LaneObservation  # noqa: E402
from perception.obstacles import ObstacleObservation  # noqa: E402
from perception.tracking import ObstacleTracker, TrackedObstacle  # noqa: E402
from pipeline import Pipeline, TeleopCommand  # noqa: E402
from policy.pure_pursuit import PolicyOutput  # noqa: E402


def lane():
    return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                           confidence=0.9, reference_x=7.0)


def car(forward=15.0, lateral=0.0):
    return ObstacleObservation(
        kind="car", forward=forward, lateral=lateral, width=1.8,
        confidence=0.9)


def track(forward=15.0, range_rate=0.0, missed=0.0):
    return TrackedObstacle(
        track_id=1, kind="car", forward=forward, lateral=0.0, width=1.8,
        confidence=0.9, range_rate=range_rate, missed_s=missed,
        last_seen=1.0)


def following_config():
    return {
        "enabled": True,
        "time_gap_s": 1.2,
        "min_gap_m": 8.0,
        "max_gap_m": 26.0,
        "stop_gap_m": 7.5,
        "resume_target_mps": 2.0,
        "hold_gap_margin_m": 1.0,
        "gain_mps_per_m": 0.6,
        "max_lead_speed_mps": 8.0,
        "track_gate_forward_m": 4.0,
        "track_gate_lateral_m": 1.5,
        "track_max_missed_s": 0.5,
        "track_rate_window_s": 0.8,
        "track_min_rate_samples": 4,
        "max_range_rate_mps": 8.0,
        "stale_track_s": 0.2,
        "lost_hold_s": 0.4,
        "lost_stop_gap_m": 14.0,
        "lost_speed_mps": 3.0,
        "path_margin_m": 0.25,
    }


class TrackingTests(unittest.TestCase):
    def test_associates_and_estimates_closing_rate(self):
        tracker = ObstacleTracker(following_config())
        tracks = []
        for index in range(8):
            tracks = tracker.update(
                [car(20.0 - 0.2 * index)], 1.0, 0.05 * index)
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].range_rate, -4.0, delta=0.1)
        self.assertEqual(tracks[0].hits, 8)

    def test_large_jump_creates_new_track(self):
        tracker = ObstacleTracker(following_config())
        tracker.update([car(20.0)], 1.0, 0.0)
        tracks = tracker.update([car(8.0)], 1.0, 0.05)
        self.assertEqual(len(tracks), 2)
        self.assertEqual({item.track_id for item in tracks}, {1, 2})

    def test_track_expires_after_missed_window(self):
        tracker = ObstacleTracker(following_config())
        tracker.update([car(20.0)], 1.0, 0.0)
        tracker.update([], 1.0, 0.2)
        self.assertEqual(len(tracker.tracks), 1)
        tracks = tracker.update([], 1.0, 0.7)
        self.assertEqual(tracks, [])


class FollowTests(unittest.TestCase):
    def test_time_gap_speed_target(self):
        follower = LeadFollower(following_config())
        output = follower.update([track(forward=20.0)], lane(), 3.5,
                                 4.0, 1.0)
        self.assertEqual(output.state, "follow")
        self.assertAlmostEqual(output.speed_cap, 4.32, delta=0.01)
        self.assertFalse(output.stop)

    def test_stop_and_resume_latch(self):
        follower = LeadFollower(following_config())
        first = follower.update([track(forward=7.0)], lane(), 3.5, 0.0, 1.0)
        self.assertTrue(first.stop)
        self.assertEqual(first.state, "hold")
        self.assertEqual(first.speed_cap, 0.0)

        held = follower.update([track(forward=8.5)], lane(), 3.5, 0.0, 1.1)
        self.assertTrue(held.stop)

        resumed = follower.update([track(forward=14.0, range_rate=1.0)],
                                  lane(), 3.5, 0.0, 1.2)
        self.assertFalse(resumed.stop)
        self.assertEqual(resumed.state, "follow")
        self.assertGreater(resumed.speed_cap, 0.0)

    def test_lost_close_stopped_leader_holds(self):
        follower = LeadFollower(following_config())
        follower.update([track(forward=12.0, range_rate=-4.0)],
                        lane(), 3.5, 4.0, 1.0)
        lost = follower.update([], lane(), 3.5, 4.0, 1.1)
        self.assertTrue(lost.stop)
        self.assertEqual(lost.reason, "leader_lost")

    def test_lost_close_moving_leader_does_not_stop(self):
        follower = LeadFollower(following_config())
        follower.update([track(forward=20.0, range_rate=0.0)],
                        lane(), 3.5, 4.0, 1.0)
        lost = follower.update([], lane(), 3.5, 4.0, 1.1)
        self.assertFalse(lost.stop)
        self.assertEqual(lost.reason, "leader_lost_hold")

    def test_adjacent_leader_is_ignored(self):
        follower = LeadFollower(following_config())
        output = follower.update([track(forward=20.0)], lane(), 3.5, 4.0, 1.0)
        self.assertEqual(output.state, "follow")
        adjacent = TrackedObstacle(
            track_id=2, kind="car", forward=9.0, lateral=3.5, width=1.8,
            confidence=0.9, last_seen=1.0)
        output = follower.update([adjacent], lane(), 3.5, 4.0, 1.1)
        self.assertEqual(output.state, "lost")


class FollowingPipelineTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
        self.lane = lane()

    class Detector:
        def detect(self, frame, sim_time=None):
            return lane()

        def draw(self, vis, observations):
            return vis

    class Obstacles:
        def __init__(self, observations):
            self.observations = observations

        def detect(self, frame, sim_time=None):
            return self.observations

        def draw(self, vis, observations):
            return vis

    class Controller:
        def __init__(self):
            self.targets = []

        def act(self, obs, state, target_speed, dt=0.05,
                lateral_offset=0.0):
            self.targets.append(target_speed)
            return PolicyOutput(steer=0.05, speed=target_speed, brake=0.0,
                                confidence=obs.confidence, debug={})

        def reset(self):
            pass

    def make_pipeline(self, observations):
        controller = self.Controller()
        pipeline = Pipeline(
            max_speed=8.0, max_steer=0.6, speed_limit=8.0,
            camera={"width": 640, "height": 480}, lane={}, policy={},
            safety={"stop_confidence": 0.12, "stop_hold_s": 0.6},
            obstacle={"enabled": True, "stop_distance_m": 8.0,
                      "slow_distance_m": 30.0, "decel_mps2": 3.0,
                      "path_margin_m": 0.25},
            following=following_config(),
            detector=self.Detector(), controller=controller,
            obstacle_detector=self.Obstacles(observations),
        )
        return pipeline, controller

    def test_pipeline_caps_speed_from_leader(self):
        pipeline, controller = self.make_pipeline([car(20.0)])
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 4.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "follow")
        self.assertAlmostEqual(control.debug["follow_cap"], 4.32, delta=0.01)
        self.assertAlmostEqual(controller.targets[-1], 4.32, delta=0.01)
        self.assertFalse(control.debug["following"]["held"])

    def test_pipeline_stops_behind_leader_without_latching(self):
        pipeline, _ = self.make_pipeline([car(7.0)])
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 1.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.speed, 0.0)
        self.assertEqual(control.brake, 1.0)
        self.assertEqual(control.debug["following"]["state"], "hold")


if __name__ == "__main__":
    unittest.main()
