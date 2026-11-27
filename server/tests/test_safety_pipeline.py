import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import LaneObservation  # noqa: E402
from perception.obstacles import ObstacleObservation  # noqa: E402
from pipeline import Pipeline, TeleopCommand  # noqa: E402
from control.pure_pursuit import PolicyOutput  # noqa: E402
from common.safety import clamp, rate_limit  # noqa: E402
from decision.obstacle_gate import StaticObstacleGate  # noqa: E402


class SafetyTests(unittest.TestCase):
    def test_clamp(self):
        self.assertEqual(clamp(5, 0, 3), 3)
        self.assertEqual(clamp(-5, 0, 3), 0)

    def test_rate_limit(self):
        self.assertAlmostEqual(rate_limit(0.0, 10.0, 1.0), 1.0)
        self.assertAlmostEqual(rate_limit(1.0, -1.0, 0.5), 0.5)
        with self.assertRaises(ValueError):
            rate_limit(0.0, 1.0, -1.0)


class StaticObstacleGateTests(unittest.TestCase):
    def gate(self):
        return StaticObstacleGate({
            "stop_distance_m": 8.0,
            "slow_distance_m": 20.0,
            "decel_mps2": 3.0,
            "path_margin_m": 0.25,
        })

    def lane(self):
        return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                               confidence=0.9, reference_x=7.0)

    def obstacle(self, forward, lateral=0.0, kind="cone", width=0.45):
        return ObstacleObservation(kind=kind, forward=forward,
                                   lateral=lateral, width=width,
                                   confidence=0.9)

    def test_slow_zone_caps_speed(self):
        out = self.gate().update(
            [self.obstacle(12.0)], self.lane(), 3.5)
        self.assertFalse(out.stop)
        self.assertAlmostEqual(out.cap, math.sqrt(2.0 * 3.0 * 4.0))
        self.assertEqual(out.obstacle.kind, "cone")

    def test_stop_zone_latches_across_empty_frames(self):
        gate = self.gate()
        out = gate.update([self.obstacle(7.0, kind="car", width=1.8)],
                          self.lane(), 3.5)
        self.assertTrue(out.stop)
        self.assertTrue(out.latched)
        self.assertTrue(gate.latched)
        empty = gate.update([], self.lane(), 3.5)
        self.assertFalse(empty.stop)
        self.assertTrue(gate.latched)
        gate.reset()
        self.assertFalse(gate.latched)

    def test_adjacent_obstacle_is_ignored(self):
        out = self.gate().update(
            [self.obstacle(10.0, lateral=3.5)], self.lane(), 3.5)
        self.assertIsNone(out.obstacle)
        self.assertFalse(out.stop)
        self.assertIsNone(out.cap)


class StubDetector:
    def __init__(self, obs):
        self.obs = obs

    def detect(self, frame, sim_time=None):
        return self.obs


class StubObstacleDetector:
    def __init__(self, observations=None, error=None):
        self.observations = observations or []
        self.error = error

    def detect(self, frame, sim_time=None):
        if self.error:
            raise RuntimeError(self.error)
        return self.observations

    def draw(self, vis, observations):
        return vis


class StubController:
    def __init__(self, steer=0.1, speed=4.0):
        self.steer = steer
        self.speed = speed
        self.resets = 0
        self.last_offset = 0.0

    def act(self, obs, state, target_speed, dt=0.05, lateral_offset=0.0):
        self.last_offset = lateral_offset
        return PolicyOutput(steer=self.steer, speed=self.speed, brake=0.0,
                            confidence=obs.confidence, debug={})

    def reset(self):
        self.resets += 1


def make_pipeline(detector=None, controller=None, obstacle=None,
                  obstacle_detector=None, avoidance=None):
    return Pipeline(
        max_speed=15.0, max_steer=0.6, speed_limit=8.0,
        camera={"width": 640, "height": 480},
        lane={}, policy={}, safety={"stop_confidence": 0.12, "stop_hold_s": 0.6},
        obstacle=obstacle, avoidance=avoidance,
        detector=detector, controller=controller,
        obstacle_detector=obstacle_detector,
    )


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)

    def test_manual_clamps_and_releases_brake(self):
        pipeline = make_pipeline()
        control = pipeline.step(
            self.frame, {"v": 1.0, "sim_time": 0.0},
            TeleopCommand(speed=20.0, steer=2.0, brake=1.0, mode="manual"))
        self.assertEqual(control.speed, 8.0)
        self.assertEqual(control.steer, 0.6)
        self.assertEqual(control.brake, 0.0)
        self.assertEqual(control.mode, "manual")

    def test_stop_keeps_brake(self):
        pipeline = make_pipeline()
        control = pipeline.step(
            self.frame, {"sim_time": 0.0},
            TeleopCommand(speed=0.0, steer=0.0, brake=1.0, mode="auto"))
        self.assertEqual(control.speed, 0.0)
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.brake, 1.0)

    def test_no_frame_stops(self):
        control = make_pipeline().step(None, {}, TeleopCommand(speed=5.0))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.brake, 1.0)
        self.assertEqual(control.confidence, 0.0)

    def test_auto_uses_detector_and_controller(self):
        obs = LaneObservation(valid=True, e=0.1, psi=0.0, kappa=0.0,
                              confidence=0.9, reference_x=7.0)
        controller = StubController(steer=-0.05, speed=4.0)
        pipeline = make_pipeline(StubDetector(obs), controller)
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=5.0, mode="auto"))
        self.assertEqual(control.mode, "auto")
        self.assertAlmostEqual(control.steer, -0.05)
        self.assertAlmostEqual(control.speed, 4.0)
        self.assertEqual(control.brake, 0.0)
        self.assertAlmostEqual(control.debug["e"], 0.1)

    def test_invalid_lane_stops(self):
        obs = LaneObservation(valid=False, confidence=0.0)
        pipeline = make_pipeline(StubDetector(obs), StubController())
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=5.0, mode="auto"))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.debug["reason"], "lane_lost")

    def test_lane_geometry_drift_stops(self):
        obs = LaneObservation(valid=True, confidence=0.9, psi=1.0,
                              rear_offset=0.0,
                              debug={"sides": "both"})
        pipeline = make_pipeline(StubDetector(obs), StubController())
        teleop = TeleopCommand(speed=5.0, mode="auto")
        frames = [np.full((480, 640, 3), i, np.uint8) for i in range(3)]
        first = pipeline.step(frames[0], {"sim_time": 0.0, "v": 3.0}, teleop)
        self.assertEqual(first.mode, "degraded")
        pipeline.step(frames[1], {"sim_time": 0.3, "v": 3.0}, teleop)
        stop = pipeline.step(frames[2], {"sim_time": 0.6, "v": 3.0}, teleop)
        self.assertEqual(stop.mode, "stop")
        self.assertEqual(stop.debug["reason"], "lane_geometry")

    def test_overspeed_stops(self):
        obs = LaneObservation(valid=True, confidence=0.9)
        pipeline = make_pipeline(StubDetector(obs), StubController())
        teleop = TeleopCommand(speed=5.0, mode="auto")
        frames = [np.full((480, 640, 3), i, np.uint8) for i in range(3)]
        first = pipeline.step(frames[0], {"sim_time": 0.0, "v": 20.0}, teleop)
        self.assertEqual(first.mode, "auto")
        pipeline.step(frames[1], {"sim_time": 0.5, "v": 20.0}, teleop)
        stop = pipeline.step(frames[2], {"sim_time": 1.1, "v": 20.0}, teleop)
        self.assertEqual(stop.mode, "stop")
        self.assertEqual(stop.debug["reason"], "overspeed")

    def test_stale_frame_stops(self):
        obs = LaneObservation(valid=True, confidence=0.9)
        pipeline = make_pipeline(StubDetector(obs), StubController())
        teleop = TeleopCommand(speed=5.0, mode="auto")
        pipeline.step(self.frame, {"sim_time": 0.0, "v": 3.0}, teleop)
        pipeline.step(self.frame, {"sim_time": 0.5, "v": 3.0}, teleop)
        stop = pipeline.step(self.frame, {"sim_time": 1.0, "v": 3.0}, teleop)
        self.assertEqual(stop.mode, "stop")
        self.assertEqual(stop.debug["reason"], "stale_frame")

    def test_sustained_low_confidence_stops(self):
        obs = LaneObservation(valid=True, confidence=0.05)
        pipeline = make_pipeline(StubDetector(obs), StubController())
        teleop = TeleopCommand(speed=5.0, mode="auto")
        first = pipeline.step(self.frame, {"sim_time": 0.0, "v": 3.0}, teleop)
        self.assertEqual(first.mode, "degraded")
        pipeline.step(self.frame, {"sim_time": 0.4, "v": 3.0}, teleop)
        stop = pipeline.step(self.frame, {"sim_time": 0.7, "v": 3.0}, teleop)
        self.assertEqual(stop.mode, "stop")
        self.assertEqual(stop.debug["reason"], "low_confidence")

    def obstacle_cfg(self):
        return {
            "enabled": True,
            "stop_distance_m": 8.0,
            "slow_distance_m": 20.0,
            "decel_mps2": 3.0,
            "path_margin_m": 0.25,
        }

    def lane_obs(self):
        return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                               confidence=0.9, reference_x=7.0)

    def test_obstacle_follow_caps_target(self):
        obstacle = ObstacleObservation(
            kind="cone", forward=10.0, lateral=0.0, width=0.45,
            confidence=0.9)
        pipeline = make_pipeline(
            StubDetector(self.lane_obs()), StubController(speed=4.0),
            obstacle=self.obstacle_cfg(),
            obstacle_detector=StubObstacleDetector([obstacle]))
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "follow")
        self.assertAlmostEqual(control.debug["target"], 3.464, delta=0.01)
        self.assertEqual(control.debug["obstacle"]["kind"], "cone")

    def test_obstacle_stop(self):
        obstacle = ObstacleObservation(
            kind="car", forward=7.5, lateral=0.0, width=1.8,
            confidence=0.9)
        pipeline = make_pipeline(
            StubDetector(self.lane_obs()), StubController(),
            obstacle=self.obstacle_cfg(),
            obstacle_detector=StubObstacleDetector([obstacle]))
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.debug["reason"], "obstacle_stop")
        self.assertEqual(control.brake, 1.0)

    def test_adjacent_obstacle_is_ignored(self):
        obstacle = ObstacleObservation(
            kind="cone", forward=10.0, lateral=3.5, width=0.45,
            confidence=0.9)
        pipeline = make_pipeline(
            StubDetector(self.lane_obs()), StubController(speed=4.0),
            obstacle=self.obstacle_cfg(),
            obstacle_detector=StubObstacleDetector([obstacle]))
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "auto")
        self.assertEqual(control.debug["target"], 8.0)

    def test_obstacle_stop_latches_after_detection_lost(self):
        obstacle = ObstacleObservation(
            kind="car", forward=7.5, lateral=0.0, width=1.8,
            confidence=0.9)
        detector = StubObstacleDetector([obstacle])
        pipeline = make_pipeline(
            StubDetector(self.lane_obs()), StubController(),
            obstacle=self.obstacle_cfg(),
            obstacle_detector=detector)
        first = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(first.mode, "stop")
        detector.observations = []
        second = pipeline.step(
            np.full((480, 640, 3), 1, np.uint8), {"sim_time": 0.05, "v": 0.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(second.mode, "stop")
        self.assertEqual(second.debug["reason"], "obstacle_stop")
        self.assertTrue(second.debug.get("latched"))

    def test_obstacle_perception_error_stops(self):
        pipeline = make_pipeline(
            StubDetector(self.lane_obs()), StubController(),
            obstacle=self.obstacle_cfg(),
            obstacle_detector=StubObstacleDetector(error="boom"))
        control = pipeline.step(
            self.frame, {"sim_time": 0.0, "v": 3.0},
            TeleopCommand(speed=8.0, mode="auto"))
        self.assertEqual(control.mode, "stop")
        self.assertEqual(control.debug["reason"], "obstacle_perception_error")


if __name__ == "__main__":
    unittest.main()
