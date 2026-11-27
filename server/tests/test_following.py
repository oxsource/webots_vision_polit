import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from decision.following import LeadFollower  # noqa: E402
from perception.lanes import LaneObservation  # noqa: E402
from perception.obstacles import ObstacleObservation  # noqa: E402
from perception.tracking import ObstacleTracker, TrackedObstacle  # noqa: E402
from pipeline import Pipeline, TeleopCommand  # noqa: E402
from control.pure_pursuit import PolicyOutput  # noqa: E402


def lane():
    return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                           confidence=0.9, reference_x=7.0)


def car(forward=15.0, lateral=0.0):
    return ObstacleObservation(
        kind="car", forward=forward, lateral=lateral, width=1.8,
        confidence=0.9)


def track(forward=15.0, range_rate=0.0, missed=0.0, source="mono",
          sigma_rate=None, lateral=0.0, track_id=1):
    return TrackedObstacle(
        track_id=track_id, kind="car", forward=forward, lateral=lateral,
        width=1.8, confidence=0.9, range_rate=range_rate, missed_s=missed,
        source=source, sigma_rate=sigma_rate, last_seen=1.0)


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
        "cap_filter_tau_s": 0.4,
        "cap_accel_mps2": 1.2,
        "acc_feedforward": True,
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
        "lost_use_closing_speed": True,
        "lost_closing_epsilon_mps": 0.3,
        "lost_search_at_lead_speed": True,
        "lost_hold_max_gap_m": 28.0,
        "source_priority": ["fusion", "radar", "mono"],
        "source_dedup_forward_m": 2.0,
        "source_dedup_lateral_m": 1.0,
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
        out = None
        # The published cap is now smoothed (EMA + accel limit), so run a few
        # seconds at a steady gap/speed and check the settled target.
        for i in range(120):
            out = follower.update([track(forward=20.0)], lane(), 3.5,
                                  4.0, i * 0.05)
        self.assertEqual(out.state, "follow")
        self.assertAlmostEqual(out.speed_cap, 4.32, delta=0.05)
        self.assertFalse(out.stop)

    def test_cap_smoothing_limits_acceleration(self):
        follower = LeadFollower(following_config())
        prev = 0.0
        for i in range(60):
            out = follower.update([track(forward=20.0)], lane(), 3.5,
                                  4.0, i * 0.05)
            self.assertLessEqual(out.speed_cap - prev, 1.2 * 0.05 + 1e-6)
            prev = out.speed_cap
        self.assertGreater(prev, 2.0)

    def test_cap_smoothing_damps_target_oscillation(self):
        follower = LeadFollower(following_config())
        raw, cap = [], []
        for i in range(120):
            # Alternate the gap so the raw law would command a sawtooth.
            gap = 20.0 if (i // 10) % 2 == 0 else 12.0
            out = follower.update([track(forward=gap)], lane(), 3.5,
                                  4.0, i * 0.05)
            if out.state == "follow":
                raw.append(out.debug.get("target_raw", out.speed_cap))
                cap.append(out.speed_cap)
        self.assertGreater(len(cap), 60)
        self.assertLess(max(cap) - min(cap), max(raw) - min(raw))

    def test_hold_resets_smoothed_cap(self):
        follower = LeadFollower(following_config())
        out = follower.update([track(forward=7.0)], lane(), 3.5, 0.0, 0.0)
        self.assertTrue(out.stop)
        self.assertEqual(out.speed_cap, 0.0)
        # Resume: the published cap restarts from standstill (small), not the raw.
        resumed = follower.update([track(forward=20.0, range_rate=1.0)],
                                  lane(), 3.5, 0.0, 0.05)
        self.assertFalse(resumed.stop)
        self.assertLess(resumed.speed_cap, 1.0)

    def test_acc_feedforward_settles_at_lead_speed(self):
        # Sensor-backed lead moving at ~4 m/s; at the equilibrium gap the ego
        # should settle at the lead speed, not oscillate around it.
        follower = LeadFollower(following_config())
        out = None
        for i in range(160):
            out = follower.update(
                [track(forward=12.8, range_rate=0.0, source="fusion",
                       sigma_rate=0.2)], lane(), 3.5, 4.0, i * 0.05)
        self.assertEqual(out.state, "follow")
        self.assertTrue(out.debug["acc"])
        self.assertAlmostEqual(out.speed_cap, 4.0, delta=0.15)

    def test_acc_disabled_falls_back_to_gap_law(self):
        cfg = following_config()
        cfg["acc_feedforward"] = False
        follower = LeadFollower(cfg)
        out = follower.update(
            [track(forward=20.0, range_rate=0.0, source="fusion",
                   sigma_rate=0.2)], lane(), 3.5, 4.0, 1.0)
        self.assertFalse(out.debug["acc"])
        self.assertAlmostEqual(out.debug["target_raw"], 4.32, delta=0.02)

    def test_mono_leader_is_not_acc(self):
        follower = LeadFollower(following_config())
        out = follower.update([track(forward=20.0, range_rate=0.0)],
                              lane(), 3.5, 4.0, 1.0)
        self.assertFalse(out.debug["acc"])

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

    def test_lost_closing_trusted_rate_holds(self):
        # A sensor-backed rate that is still closing is a real approach: hold
        # regardless of the x gap.
        follower = LeadFollower(following_config())
        follower.update([track(forward=18.0, range_rate=-3.0,
                               source="fusion", sigma_rate=0.2)],
                        lane(), 3.5, 4.0, 1.0)
        lost = follower.update([], lane(), 3.5, 4.0, 1.1)
        self.assertTrue(lost.stop)
        self.assertEqual(lost.reason, "leader_lost_closing")
        self.assertTrue(lost.debug["closing"])

    def test_lost_opening_trusted_rate_keeps_searching(self):
        # x gap 13.5 m would trip the old LOS rule (<= lost_stop_gap 14 m). A
        # sensor-backed opening lead is pulling away, so keep searching.
        follower = LeadFollower(following_config())
        follower.update([track(forward=13.5, range_rate=1.5,
                               source="fusion", sigma_rate=0.2)],
                        lane(), 3.5, 2.0, 1.0)
        lost = follower.update([], lane(), 3.5, 2.0, 1.1)
        self.assertFalse(lost.stop)
        self.assertNotEqual(lost.reason, "leader_lost_closing")

    def test_lost_mono_rate_falls_back_to_gap(self):
        # A monocular rate has no sigma_rate, so its sign is not trusted: the
        # conservative x-gap rule still holds at close range.
        follower = LeadFollower(following_config())
        follower.update([track(forward=12.0, range_rate=3.0)],
                        lane(), 3.5, 4.0, 1.0)
        lost = follower.update([], lane(), 3.5, 4.0, 1.1)
        self.assertTrue(lost.stop)
        self.assertEqual(lost.reason, "leader_lost")

    def test_lost_opening_trusted_searches_at_lead_speed(self):
        # A trusted opening lead: after the brief cap-hold, cruise at the last
        # lead speed (not the fixed 3 m/s) so the ego does not drift back.
        follower = LeadFollower(following_config())
        follower.update([track(forward=14.0, range_rate=1.5, source="fusion",
                               sigma_rate=0.2)], lane(), 3.5, 2.0, 1.0)
        lost = follower.update([], lane(), 3.5, 2.0, 1.6)   # age 0.6 > 0.4
        self.assertFalse(lost.stop)
        self.assertEqual(lost.reason, "leader_lost_cruise")
        self.assertAlmostEqual(lost.speed_cap, 3.5, delta=0.2)

    def test_stale_hold_released_when_trusted_lead_opens(self):
        follower = LeadFollower(following_config())
        # Hold behind a slow lead (near-min-gap path), trusted rate opening.
        held = follower.update([track(forward=8.5, range_rate=2.0,
                                      source="fusion", sigma_rate=0.2)],
                               lane(), 3.5, 0.0, 1.0)
        self.assertTrue(held.stop)
        # Lost, trusted, opening and gap > stop band -> release, do not stall.
        lost = follower.update([], lane(), 3.5, 0.0, 1.2)
        self.assertFalse(lost.stop)
    def test_source_priority_prefers_fusion_over_colocated_mono(self):
        follower = LeadFollower(following_config())
        mono = track(forward=15.0, source="mono", track_id=1)
        fusion = track(forward=15.4, source="fusion", sigma_rate=0.2,
                       track_id=7)
        out = follower.update([mono, fusion], lane(), 3.5, 4.0, 1.0)
        self.assertEqual(out.state, "follow")
        self.assertEqual(out.leader.source, "fusion")
        self.assertEqual(out.leader.track_id, 7)

    def test_source_priority_keeps_closer_distinct_mono(self):
        # Source priority must not skip a genuinely closer, distinct obstacle.
        follower = LeadFollower(following_config())
        mono = track(forward=10.0, source="mono", track_id=1)
        fusion = track(forward=22.0, source="fusion", sigma_rate=0.2,
                       track_id=7)
        out = follower.update([mono, fusion], lane(), 3.5, 4.0, 1.0)
        self.assertEqual(out.leader.track_id, 1)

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
        following_debug = control.debug["following"]
        # The gap law still asks for 4.32 m/s; the published cap is smoothed
        # from standstill on the first frame, so it is below the raw target.
        self.assertAlmostEqual(following_debug["target_raw"], 4.32, delta=0.01)
        self.assertLess(control.debug["follow_cap"],
                        following_debug["target_raw"])
        self.assertAlmostEqual(controller.targets[-1],
                               control.debug["follow_cap"], delta=1e-6)
        self.assertFalse(following_debug["held"])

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
