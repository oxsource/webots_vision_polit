import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server"))

from tools import sr_pick_run  # noqa: E402


class SrPickRunTests(unittest.TestCase):
    def make(self, root: Path, name: str, world: str | None) -> None:
        run = root / name
        run.mkdir()
        if world is not None:
            (run / "run.json").write_text(json.dumps({"world": world}),
                                          encoding="utf-8")

    def test_prefers_the_requested_world_over_a_newer_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.make(root, "run_20260101-000000", "track.wbt")
            self.make(root, "run_20260102-000000", "track_obstacle.wbt")
            old = sr_pick_run.ARTIFACTS
            sr_pick_run.ARTIFACTS = root
            try:
                run, matched = sr_pick_run.pick("track.wbt")
                self.assertEqual(run.name, "run_20260101-000000")
                self.assertTrue(matched)
                # Without a world the newest run wins, as before.
                run, _ = sr_pick_run.pick()
                self.assertEqual(run.name, "run_20260102-000000")
            finally:
                sr_pick_run.ARTIFACTS = old

    def test_falls_back_with_a_warning_when_no_run_matches(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Older recordings predate run.json; they must still be usable.
            self.make(root, "run_20260101-000000", None)
            old = sr_pick_run.ARTIFACTS
            sr_pick_run.ARTIFACTS = root
            try:
                run, matched = sr_pick_run.pick("track.wbt")
                self.assertEqual(run.name, "run_20260101-000000")
                self.assertFalse(matched)
            finally:
                sr_pick_run.ARTIFACTS = old

    def test_no_runs_is_not_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            old = sr_pick_run.ARTIFACTS
            sr_pick_run.ARTIFACTS = Path(tmp)
            try:
                self.assertEqual(sr_pick_run.pick("track.wbt"), (None, False))
            finally:
                sr_pick_run.ARTIFACTS = old


if __name__ == "__main__":
    unittest.main()
