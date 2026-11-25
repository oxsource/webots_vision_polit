import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))
sys.path.insert(0, str(ROOT / "server"))

from pipeline import Control  # noqa: E402
from tools.replay import build_header, compare_control, target_speeds  # noqa: E402


def control(**overrides):
    values = {
        "seq": 1, "mode": "auto", "steer": 0.1, "speed": 2.0, "brake": 0.0,
        "confidence": 0.9,
        "debug": {"e": 0.1, "psi": 0.01, "kappa": 0.001},
    }
    values.update(overrides)
    return Control(**values)


class ReplayTests(unittest.TestCase):
    def test_compare_identical(self):
        expected = {"mode": "auto", "steer": 0.1, "speed": 2.0,
                    "confidence": 0.9,
                    "debug": {"e": 0.1, "psi": 0.01, "kappa": 0.001}}
        result = compare_control(control(), expected, 2e-3)
        self.assertEqual(result["mismatches"], {})

    def test_compare_detects_steer_and_mode(self):
        expected = {"mode": "degraded", "steer": 0.3, "speed": 2.0,
                    "confidence": 0.9,
                    "debug": {"e": 0.1, "psi": 0.01, "kappa": 0.001}}
        result = compare_control(control(), expected, 2e-3)
        self.assertIn("steer", result["mismatches"])
        self.assertIn("mode", result["mismatches"])

    def test_build_header(self):
        rec = {"sim_time": 1.5, "client_v": 2.0, "client_steer": 0.1,
               "yaw_rate": -0.2, "gps": [1, 2, 3]}
        header = build_header(rec)
        self.assertEqual(header["sim_time"], 1.5)
        self.assertEqual(header["v"], 2.0)
        self.assertEqual(header["steer"], 0.1)
        self.assertEqual(header["gps"], [1, 2, 3])

    def test_target_propagation(self):
        records = {
            1: {"control": {"debug": {"target": 5.0}}},
            2: {"control": {"debug": {}}},
            3: {"control": {"debug": {"target": 3.0}}},
        }
        targets = target_speeds(records)
        self.assertEqual(targets[1], 5.0)
        self.assertEqual(targets[2], 5.0)
        self.assertEqual(targets[3], 3.0)

    def test_teleop_target_wins_over_follow_target(self):
        records = {
            1: {"control": {"debug": {"teleop_target": 5.0,
                                      "target": 5.0}}},
            2: {"control": {"debug": {"teleop_target": 5.0,
                                      "target": 0.0}}},
        }
        targets = target_speeds(records)
        self.assertEqual(targets[1], 5.0)
        self.assertEqual(targets[2], 5.0)


if __name__ == "__main__":
    unittest.main()
