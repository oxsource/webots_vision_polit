import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import LaneObservation  # noqa: E402
from control.pure_pursuit import (PolicyConfig, PurePursuitPolicy,  # noqa: E402
                                 VehicleState)


def obs(e=0.0, psi=0.0, kappa=0.0, confidence=0.95, reference_x=7.0):
    return LaneObservation(valid=True, e=e, psi=psi, kappa=kappa,
                          confidence=confidence, reference_x=reference_x)


def run(policy, obs_value, target=5.0, v=5.0, steps=10, dt=0.1):
    out = None
    for _ in range(steps):
        out = policy.act(obs_value, VehicleState(v=v), target, dt)
    return out


class PurePursuitTests(unittest.TestCase):
    def test_straight_centered_keeps_wheel_straight(self):
        out = run(PurePursuitPolicy(), obs(), steps=20)
        self.assertAlmostEqual(out.steer, 0.0, places=6)
        self.assertAlmostEqual(out.speed, 5.0, places=3)

    def test_left_target_steers_left_negative_webots(self):
        out = run(PurePursuitPolicy(), obs(e=1.0), steps=3, dt=0.2)
        self.assertLess(out.steer, -0.05)
        self.assertGreater(out.debug["delta_iso"], 0.0)
        self.assertGreater(out.debug["alpha"], 0.0)

    def test_lateral_offset_targets_adjacent_lane_left(self):
        policy = PurePursuitPolicy()
        centered = policy.act(
            obs(), VehicleState(v=4.0), 4.0, 0.1)
        shifted = policy.act(
            obs(), VehicleState(v=4.0), 4.0, 0.1, lateral_offset=3.5)
        self.assertAlmostEqual(centered.steer, 0.0, places=6)
        self.assertLess(shifted.steer, -0.05)
        self.assertGreater(shifted.debug["y_target"], centered.debug["y_target"])
        self.assertAlmostEqual(shifted.debug["lateral_offset"], 3.5)

    def test_curvature_limits_speed(self):
        cfg = PolicyConfig(lat_accel_max=2.0)
        out = run(PurePursuitPolicy(cfg), obs(kappa=0.1), target=8.0, steps=20, dt=0.1)
        expected = math.sqrt(2.0 / 0.1)
        self.assertAlmostEqual(out.speed, expected, delta=0.05)

    def test_low_confidence_caps_speed(self):
        out = run(PurePursuitPolicy(), obs(confidence=0.2), target=5.0,
                  steps=20, dt=0.1)
        self.assertAlmostEqual(out.speed, 2.0, delta=0.05)

    def test_lookahead_scales_with_speed(self):
        policy = PurePursuitPolicy()
        slow = policy.act(obs(), VehicleState(v=0.0), 5.0, 0.05)
        fast = policy.act(obs(), VehicleState(v=10.0), 5.0, 0.05)
        self.assertAlmostEqual(slow.debug["lookahead"], 5.0, places=3)
        self.assertAlmostEqual(fast.debug["lookahead"], 9.0, places=3)

    def test_steer_rate_limited(self):
        out = run(PurePursuitPolicy(), obs(e=1.0), steps=1, dt=0.05)
        self.assertLessEqual(abs(out.steer), 2.0 * 0.05 + 1e-9)


if __name__ == "__main__":
    unittest.main()
