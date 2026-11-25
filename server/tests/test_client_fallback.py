import importlib.util
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CLIENT_DIR = ROOT / "client" / "controllers" / "autopilot"
sys.path.insert(0, str(CLIENT_DIR))

# The real autopilot imports Webots' ``vehicle`` module only inside Webots.
# A stand-in keeps this pure timing test runnable with the server test suite.
vehicle = types.ModuleType("vehicle")
vehicle.Driver = object
sys.modules.setdefault("vehicle", vehicle)

spec = importlib.util.spec_from_file_location("autopilot_fallback", CLIENT_DIR / "autopilot.py")
autopilot = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = autopilot
spec.loader.exec_module(autopilot)


class ClientFallbackTests(unittest.TestCase):
    def setUp(self):
        self.cmd = autopilot.Command(speed=8.0, steer=0.2, brake=0.0, mode="auto")

    def test_transient_late_reply_holds_steering(self):
        cmd = autopilot.safe_command(10.5, 10.0, self.cmd, 0.25, 1.0)
        self.assertEqual(cmd.mode, "degraded")
        self.assertAlmostEqual(cmd.steer, 0.2)
        self.assertLess(cmd.speed, 8.0)

    def test_long_loss_stops_without_centering(self):
        cmd = autopilot.safe_command(11.2, 10.0, self.cmd, 0.25, 1.0)
        self.assertEqual(cmd.mode, "stop")
        self.assertAlmostEqual(cmd.steer, 0.2)
        self.assertEqual(cmd.speed, 0.0)
        self.assertEqual(cmd.brake, 1.0)

    def test_no_connection_uses_stop(self):
        cmd = autopilot.safe_command(10.0, 0.0, self.cmd, 0.25, 1.0)
        self.assertEqual(cmd.mode, "stop")
        self.assertEqual(cmd.speed, 0.0)


if __name__ == "__main__":
    unittest.main()
