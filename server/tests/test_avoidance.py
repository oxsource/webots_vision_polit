import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from decision.avoidance import AvoidancePlanner  # noqa: E402
from perception.lanes import LaneObservation  # noqa: E402
from perception.obstacles import (  # noqa: E402
    ObstacleObservation, obstacle_in_path,
)
from pipeline import Pipeline, TeleopCommand  # noqa: E402
from control.pure_pursuit import PolicyOutput  # noqa: E402


def avoidance_config():
    return {
        "enabled": True,
        "trigger_distance_m": 30.0,
        "min_trigger_distance_m": 18.0,
        "lane_offset_m": 3.5,
        "speed_mps": 4.0,
        "offset_rate_mps": 1.6,
        "adjacent_horizon_m": 30.0,
        "path_margin_m": 0.25,
        "pass_distance_m": 8.0,
        "return_after_m": 12.0,
        "abort_on_adjacent": False,
        "assume_no_rear_traffic": True,
    }


def lane_obs():
    return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                           confidence=0.9, reference_x=7.0)


def blocker(forward=28.0, lateral=0.0, width=1.8):
    return ObstacleObservation(
        kind="car", forward=forward, lateral=lateral, width=width,
        confidence=0.9)


class AvoidancePlannerTests(unittest.TestCase):
    def setUp(self):
        self.cfg = avoidance_config()

    def test_starts_and_ramps_to_adjacent_lane(self):
        planner = AvoidancePlanner(self.cfg)
        first = planner.update(lane_obs(), [blocker()], 3.5, 8.0, 0.1)
        self.assertTrue(first.active)
        self.assertEqual(first.state, "shift")
        self.assertEqual(first.reason, "start")
        self.assertAlmostEqual(first.speed_cap, 4.0)
        self.assertGreater(first.offset, 0.0)

        for _ in range(30):
            output = planner.update(
                lane_obs(), [blocker()], 3.5, 4.0, 0.1)
        self.assertEqual(output.state, "pass")
        self.assertAlmostEqual(output.offset, 3.5, places=6)
        self.assertAlmostEqual(output.speed_cap, 4.0)

    def test_adjacent_lane_occupancy_blocks_start(self):
        planner = AvoidancePlanner(self.cfg)
        output = planner.update(
            lane_obs(), [blocker(), blocker(lateral=3.5)], 3.5, 8.0, 0.1)
        self.assertFalse(output.active)
        self.assertEqual(output.reason, "adjacent_blocked")

    def test_close_blocker_does_not_start_avoidance(self):
        planner = AvoidancePlanner(self.cfg)
        output = planner.update(lane_obs(), [blocker(forward=10.0)],
                                3.5, 8.0, 0.1)
        self.assertFalse(output.active)
        self.assertEqual(output.reason, "too_close")

    def test_returns_to_original_lane_after_passing(self):
        planner = AvoidancePlanner(self.cfg)
        for _ in range(30):
            planner.update(lane_obs(), [blocker()], 3.5, 4.0, 0.1)
        passed = blocker(forward=7.5)
        for _ in range(31):
            output = planner.update(
                lane_obs(), [passed], 3.5, 4.0, 0.1)
        self.assertEqual(output.state, "return")
        self.assertLess(output.offset, 3.5)
        for _ in range(30):
            output = planner.update(
                lane_obs(), [passed], 3.5, 4.0, 0.1)
        self.assertEqual(output.state, "cruise")
        self.assertEqual(output.offset, 0.0)
        self.assertEqual(output.reason, "too_close")

    def test_adjacent_traffic_aborts_active_shift(self):
        self.cfg["abort_on_adjacent"] = True
        planner = AvoidancePlanner(self.cfg)
        for _ in range(10):
            planner.update(lane_obs(), [blocker()], 3.5, 8.0, 0.1)
        output = planner.update(
            lane_obs(), [blocker(), blocker(lateral=3.5)], 3.5, 8.0, 0.1)
        self.assertEqual(output.state, "return")
        self.assertTrue(output.debug["aborted"])
        self.assertEqual(output.reason, "adjacent_blocked")
        self.assertGreater(output.offset, 0.0)

    def test_disabled_planner_stays_cruise(self):
        planner = AvoidancePlanner({"enabled": False})
        output = planner.update(lane_obs(), [blocker()], 3.5, 8.0, 0.1)
        self.assertFalse(output.active)
        self.assertEqual(output.offset, 0.0)


class AvoidancePipelineTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)

    def test_pipeline_uses_avoidance_offset(self):
        class StubController:
            def __init__(self):
                self.last_offset = 0.0
                self.resets = 0

            def act(self, obs, state, target_speed, dt=0.05,
                    lateral_offset=0.0):
                self.last_offset = lateral_offset
                return PolicyOutput(
                    steer=-0.05, speed=target_speed, brake=0.0,
                    confidence=obs.confidence, debug={})

            def reset(self):
                self.resets += 1

        class StubDetector:
            def detect(self, frame, sim_time=None):
                return lane_obs()

            def draw(self, vis, observations):
                return vis

        class StubTargetDetector:
            def detect(self, frame, sim_time=None):
                return LaneObservation(
                    valid=True, e=3.5, psi=0.0, kappa=0.0,
                    confidence=0.9, reference_x=7.0)

            def draw(self, vis, observations):
                return vis

        class StubObstacleDetector:
            def __init__(self, observations):
                self.observations = observations

            def detect(self, frame, sim_time=None):
                return self.observations

            def draw(self, vis, observations):
                return vis

        controller = StubController()
        pipeline = Pipeline(
            max_speed=8.0, max_steer=0.6, speed_limit=8.0,
            camera={"width": 640, "height": 480}, lane={}, policy={},
            safety={"stop_confidence": 0.12, "stop_hold_s": 0.6},
            obstacle={"enabled": True, "stop_distance_m": 8.0,
                      "slow_distance_m": 30.0, "decel_mps2": 3.0,
                      "path_margin_m": 0.25},
            avoidance=avoidance_config(),
            detector=StubDetector(), controller=controller,
            target_detector=StubTargetDetector(),
            obstacle_detector=StubObstacleDetector([blocker()]),
        )
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 8.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "avoid")
        self.assertAlmostEqual(control.speed, 4.0, places=3)
        self.assertLess(controller.last_offset, 0.0)
        self.assertEqual(control.debug["avoidance"]["state"], "shift")

    def test_path_offset_clears_blocker(self):
        lane = lane_obs()
        item = blocker(forward=10.0)
        self.assertTrue(obstacle_in_path(item, lane, 3.5))
        self.assertFalse(obstacle_in_path(
            item, lane, 3.5, path_offset=3.5))

    def test_path_width_cap_ignores_clipped_bbox(self):
        lane = LaneObservation(valid=True, e=-3.56, psi=0.0, kappa=0.0,
                               confidence=0.9, reference_x=7.0)
        clipped = blocker(forward=8.0, lateral=-2.51, width=2.75)
        self.assertTrue(obstacle_in_path(
            clipped, lane, 3.5, path_offset=3.5))
        self.assertFalse(obstacle_in_path(
            clipped, lane, 3.5, path_offset=3.5, width_cap=1.75))
        self.assertFalse(obstacle_in_path(
            clipped, lane, 3.5, path_offset=3.5,
            width_cap=1.75, corridor_half_width=0.95))


if __name__ == "__main__":
    unittest.main()
