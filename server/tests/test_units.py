import importlib.util
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
UNITS = ROOT / "client" / "controllers" / "autopilot" / "units.py"


def load_units():
    spec = importlib.util.spec_from_file_location("client_units", UNITS)
    module = importlib.util.module_from_spec(spec)
    sys.modules["client_units"] = module
    spec.loader.exec_module(module)
    return module


class SpeedUnitTests(unittest.TestCase):
    def test_roundtrip(self):
        units = load_units()
        self.assertAlmostEqual(units.mps_to_kmh(2.0), 7.2)
        self.assertAlmostEqual(units.kmh_to_mps(7.2), 2.0)
        self.assertAlmostEqual(units.kmh_to_mps(units.mps_to_kmh(8.0)), 8.0)


if __name__ == "__main__":
    unittest.main()
