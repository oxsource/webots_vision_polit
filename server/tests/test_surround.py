import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import CameraModel  # noqa: E402
from perception.surround import SurroundBEV, SurroundCamera  # noqa: E402


class CameraYawTests(unittest.TestCase):
    def test_left_camera_roundtrip(self):
        model = CameraModel(width=640, height=480, fov=1.2, pitch=0.4,
                            yaw=np.pi / 2, mount_x=0.0, mount_y=0.0,
                            mount_z=2.0)
        u, v = model.project(0.0, 10.0)
        self.assertAlmostEqual(u, model.cx, places=4)
        gx, gy = model.unproject(u, v)
        self.assertAlmostEqual(gx, 0.0, places=4)
        self.assertAlmostEqual(gy, 10.0, places=4)

    def test_point_behind_a_side_camera_is_invalid(self):
        model = CameraModel(width=640, height=480, fov=1.2, pitch=0.4,
                            yaw=np.pi / 2, mount_x=0.0, mount_y=0.0,
                            mount_z=2.0)
        u, v, valid = model.project_many(np.array([0.0]),
                                         np.array([-10.0]))
        self.assertFalse(bool(valid[0]))
        self.assertTrue(np.isnan(u[0]))


class SurroundTests(unittest.TestCase):
    def make_camera(self, name, yaw):
        return SurroundCamera(name, CameraModel(
            width=320, height=240, fov=1.2, pitch=0.5, yaw=yaw,
            mount_x=0.0, mount_y=0.0, mount_z=2.0))

    def test_four_cameras_fill_the_quadrants(self):
        cameras = [
            self.make_camera("front", 0.0),
            self.make_camera("left", np.pi / 2),
            self.make_camera("right", -np.pi / 2),
            self.make_camera("rear", np.pi),
        ]
        frames = {
            "front": np.full((240, 320, 3), (0, 0, 255), np.uint8),
            "left": np.full((240, 320, 3), (0, 255, 0), np.uint8),
            "right": np.full((240, 320, 3), (255, 0, 0), np.uint8),
            "rear": np.full((240, 320, 3), (255, 255, 255), np.uint8),
        }
        bev = SurroundBEV(cameras, x_min=-18, x_max=18,
                          y_min=-18, y_max=18, res=0.2)
        out = bev.render(frames)
        self.assertEqual(out.shape[0], bev._rows)
        self.assertEqual(out.shape[1], bev._cols)

        def at(x, y):
            col, row = bev._px(x, y)
            return out[row, col]

        self.assertGreater(int(at(10, 0)[2]), 150)   # front: red
        self.assertGreater(int(at(0, 10)[1]), 150)   # left: green
        self.assertGreater(int(at(0, -10)[0]), 150)  # right: blue
        self.assertGreater(int(at(-10, 0).min()), 150)  # rear: white

    def test_from_hello_uses_camera_specs(self):
        hello = {"cameras": [
            {"name": "front", "w": 640, "h": 480, "fov": 1.2,
             "mount": [3.2, 0.0, 1.3], "yaw": 0.0, "pitch": 0.2},
            {"name": "left", "w": 320, "h": 240, "fov": 1.8,
             "mount": [1.35, 0.9, 1.3], "yaw": 1.5708, "pitch": 0.35},
        ]}
        bev = SurroundBEV.from_hello(hello)
        self.assertIsNotNone(bev)
        self.assertEqual([c.name for c in bev.cameras], ["front", "left"])
        self.assertEqual(bev.cameras[1].model.width, 320)


if __name__ == "__main__":
    unittest.main()
