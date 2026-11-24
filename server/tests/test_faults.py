import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from faults import FaultConfig, FaultInjector  # noqa: E402


def frame(value=128):
    return np.full((48, 64, 3), value, np.uint8)


class FaultTests(unittest.TestCase):
    def test_inactive_returns_same_frame(self):
        injector = FaultInjector({"mode": "blur", "start_s": 5.0})
        img = frame()
        self.assertIs(injector.apply(img, 0.0), img)
        self.assertIsNone(injector.mode_at(0.0))

    def test_schedule(self):
        injector = FaultInjector(FaultConfig(mode="black", start_s=5.0, duration_s=2.0))
        self.assertFalse(injector.active(4.9))
        self.assertTrue(injector.active(5.0))
        self.assertTrue(injector.active(6.9))
        self.assertFalse(injector.active(7.0))

    def test_black(self):
        injector = FaultInjector({"mode": "black"})
        out = injector.apply(frame(200), 0.0)
        self.assertTrue(np.all(out == 0))

    def test_darken(self):
        injector = FaultInjector({"mode": "darken", "severity": 0.5})
        img = frame(200)
        out = injector.apply(img, 0.0)
        self.assertLess(float(out.mean()), float(img.mean()))

    def test_occlude_right(self):
        injector = FaultInjector({"mode": "occlude", "side": "right",
                                  "severity": 0.5})
        img = frame(200)
        out = injector.apply(img, 0.0)
        self.assertTrue(np.all(out[:, 32:] == 0))
        self.assertTrue(np.all(out[:, :32] == 200))

    def test_missing_periodic(self):
        injector = FaultInjector({"mode": "missing", "period": 2})
        outputs = [injector.apply(frame(), 0.0) for _ in range(4)]
        self.assertIsNotNone(outputs[0])
        self.assertIsNone(outputs[1])
        self.assertIsNotNone(outputs[2])
        self.assertIsNone(outputs[3])

    def test_freeze_holds_pre_fault_frame(self):
        injector = FaultInjector({"mode": "freeze"})
        before = frame(10)
        injector.apply(before, 0.0)
        out = injector.apply(frame(200), 0.1)
        self.assertTrue(np.all(out == 10))

    def test_blur_and_noise_change_pixels(self):
        checker = np.indices((48, 64)).sum(axis=0).astype(np.uint8) * 8
        img = np.dstack([checker] * 3)
        blur = FaultInjector({"mode": "blur", "severity": 1.0}).apply(img, 0.0)
        noise = FaultInjector({"mode": "noise", "severity": 1.0,
                               "seed": 3}).apply(img, 0.0)
        self.assertFalse(np.array_equal(blur, img))
        self.assertFalse(np.array_equal(noise, img))


if __name__ == "__main__":
    unittest.main()
