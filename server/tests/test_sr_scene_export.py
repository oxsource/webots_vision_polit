import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server"))
sys.path.insert(0, str(ROOT / "server" / "src"))

from tools.sr_scene_export import export  # noqa: E402


def record(seq=1, sim_time=0.05, x=10.0, y=20.0, yaw=0.0):
    return {
        "seq": seq,
        "sim_time": sim_time,
        "gps": [x, y, 0.4],
        "yaw": yaw,
        "client_v": 1.0,
        "radar_raw": {"targets": [[10.0, -2.0, 0.0, -40.0]]},
        "control": {
            "mode": "auto",
            "speed": 1.0,
            "brake": 0.0,
            "debug": {
                "target": 1.0,
                "e": 0.0,
                "psi": 0.0,
                "kappa": 0.0,
                "ego_lane": {"valid": True, "e": 0.0, "psi": 0.0,
                             "confidence": 0.9},
                "obstacles": [{"kind": "car", "forward": 12.0, "lateral": 0.0,
                               "width": 1.8, "confidence": 0.9}],
                "tracks": [{"id": 1, "kind": "car", "source": "fusion",
                            "forward": 12.0, "lateral": 0.0, "width": 1.8,
                            "range_rate": -2.0, "sigma_rate": 0.2,
                            "missed_s": 0.0}],
                "radar": {"ttc_s": 6.0},
            },
        },
    }


class SrSceneExportTests(unittest.TestCase):
    def write_run(self, root: Path, records: list[dict]) -> Path:
        run = root / "run_test"
        (run / "frames").mkdir(parents=True)
        (run / "frames" / "000001.jpg").write_bytes(b"\xff\xd8\xff\xd9")
        with (run / "control.jsonl").open("w", encoding="utf-8") as handle:
            for item in records:
                handle.write(json.dumps(item) + "\n")
        return run

    def test_export_minimal_scene(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record()])
            out = root / "out"
            summary = export(run, out)
            self.assertEqual(summary["frames"], 1)
            self.assertEqual(summary["images"], 1)
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            self.assertEqual(scene["version"], 1)
            self.assertFalse(scene["meta"]["truth_fed_back"])
            self.assertGreater(len(scene["static"]["centerline"]), 100)
            self.assertEqual(len(scene["static"]["road_left"]),
                             len(scene["static"]["centerline"]))
            self.assertEqual(len(scene["static"]["shoulder_left"]),
                             len(scene["static"]["centerline"]))
            self.assertIn("camera_hfov_rad", scene["meta"]["sensors"])
            frame = scene["frames"][0]
            self.assertEqual(frame["camera"], "frames/000001.jpg")
            self.assertTrue((out / "frames" / "000001.jpg").exists())
            self.assertTrue(frame["lane"]["valid"])
            self.assertAlmostEqual(frame["lane"]["e"], 0.0)
            self.assertAlmostEqual(frame["ego"]["x"], 10.0)
            # radar distance 10 m -> forward 11.58 m -> world x 21.58 m
            self.assertGreater(frame["radar"][0]["x"], 21.0)
            self.assertLess(frame["radar"][0]["x"], 22.0)
            self.assertEqual(frame["tracks"][0]["kind"], "car")
            self.assertEqual(frame["hud"]["mode"], "auto")
            self.assertAlmostEqual(frame["hud"]["ttc"], 6.0)

    def test_stride_keeps_first_sample(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record(1, 0.05), record(2, 0.10)])
            scene_path = root / "out" / "scene.json"
            summary = export(run, root / "out", stride=2)
            self.assertEqual(summary["frames"], 1)
            scene = json.loads(scene_path.read_text(encoding="utf-8"))
            self.assertEqual(scene["frames"][0]["seq"], 1)


if __name__ == "__main__":
    unittest.main()
