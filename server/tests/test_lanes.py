import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import CameraModel, GroundBEV, LaneDetector  # noqa: E402


def straight_points(center=0.0, s_min=6.8, s_max=9.5, count=40):
    s = np.linspace(s_min, s_max, count)
    left = np.column_stack([s, np.full_like(s, center + 2.0)])
    right = np.column_stack([s, np.full_like(s, center - 2.0)])
    return left, right


class CameraModelTests(unittest.TestCase):
    def setUp(self):
        self.model = CameraModel()

    def test_projection_orientation(self):
        u_left, v_left = self.model.project(7.0, 2.0)
        u_right, v_right = self.model.project(7.0, -2.0)
        self.assertLess(u_left, self.model.cx)      # +Y is image left
        self.assertGreater(u_right, self.model.cx)  # -Y is image right
        self.assertAlmostEqual(v_left, v_right, places=6)
        self.assertGreater(v_left, self.model.cy)

    def test_projection_forward_monotonic(self):
        v_near = self.model.project(7.0, 0.0)[1]
        v_far = self.model.project(20.0, 0.0)[1]
        self.assertGreater(v_near, v_far)
        self.assertGreater(v_far, 0.0)
        self.assertLess(v_far, self.model.cy)
    def test_unproject_ground_roundtrip(self):
        for x, y in ((7.0, 0.0), (18.0, -1.75), (20.0, 3.5)):
            u, v = self.model.project(x, y)
            gx, gy = self.model.unproject(u, v)
            self.assertAlmostEqual(gx, x, places=5)
            self.assertAlmostEqual(gy, y, places=5)


class BEVTests(unittest.TestCase):
    def setUp(self):
        self.bev = GroundBEV(CameraModel())

    def test_roundtrip_mapping(self):
        self.assertAlmostEqual(self.bev.s_of(self.bev.row_of(6.8)), 6.8, places=5)
        self.assertAlmostEqual(self.bev.y_of(self.bev.col_of(2.0)), 2.0, places=5)
        self.assertEqual(self.bev.valid_mask().shape, (self.bev.rows, self.bev.cols))


class LaneFitTests(unittest.TestCase):
    def make_detector(self):
        return LaneDetector(CameraModel(), lane_width=4.0, draw_debug=False)

    def stats(self, count):
        return {"rows": 90, "both": count, "left": count, "right": count}

    def test_straight_centered(self):
        left, right = straight_points(0.0)
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(left)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, places=2)
        self.assertAlmostEqual(obs.psi, 0.0, places=3)
        self.assertAlmostEqual(obs.kappa, 0.0, places=3)
        self.assertGreater(obs.confidence, 0.8)
        self.assertAlmostEqual(obs.debug["width"], 4.0, places=2)

    def test_straight_offset(self):
        left, right = straight_points(0.45)
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(left)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.45, places=2)
        self.assertAlmostEqual(obs.y_at(10.0), 0.45, places=2)

    def test_left_curve(self):
        radius = 15.0
        s = np.linspace(6.8, 9.5, 50)
        center = radius - np.sqrt(radius ** 2 - s ** 2)
        left = np.column_stack([s, center + 2.0])
        right = np.column_stack([s, center - 2.0])
        obs = self.make_detector()._fit(
            left.tolist(), right.tolist(), self.stats(len(s)), 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 15.0 - math.sqrt(225.0 - 49.0), delta=0.05)
        self.assertAlmostEqual(obs.psi, math.atan(7.0 / math.sqrt(225.0 - 49.0)),
                               delta=0.02)
        self.assertAlmostEqual(obs.kappa, 1.0 / radius, delta=0.02)
        self.assertGreater(obs.confidence, 0.6)

    def test_single_line_infers_center(self):
        left, _ = straight_points(0.5)
        obs = self.make_detector()._fit(
            left.tolist(), [], {"rows": 90, "both": 0, "left": len(left), "right": 0},
            0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.5, places=2)
        self.assertLess(obs.confidence, 0.8)

    def test_single_line_calibration_bias(self):
        detector = LaneDetector(CameraModel(), lane_width=4.0, draw_debug=False, line_bias=0.2)
        s = np.linspace(6.8, 9.5, 40)
        line = np.column_stack([s, np.full_like(s, 2.0)])
        obs = detector._fit([], line.tolist(),
                            {"rows": 34, "both": 0, "left": 0, "right": 40},
                            0.0, prior=np.array([0.0, 0.0, 0.0]))
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, -0.2, delta=0.05)

    def test_no_lines_invalid(self):
        obs = self.make_detector()._fit(
            [], [], {"rows": 90, "both": 0, "left": 0, "right": 0}, 0.0)
        self.assertFalse(obs.valid)
        self.assertEqual(obs.confidence, 0.0)


class LaneAssignmentTests(unittest.TestCase):
    def make_detector(self):
        return LaneDetector(CameraModel(), lane_width=3.5, draw_debug=False)

    def test_lane_index_follows_the_yellow_centre_line(self):
        detector = self.make_detector()
        self.assertEqual(detector._update_lane_index("yellow", "white"), 0)
        # A single frame is not enough: it takes three agreeing frames.
        self.assertEqual(detector._update_lane_index("white", "yellow"), 0)
        self.assertEqual(detector._update_lane_index("white", "yellow"), 0)
        self.assertEqual(detector._update_lane_index("white", "yellow"), 1)
        # Unknown colour holds the assignment.
        self.assertEqual(detector._update_lane_index("unknown", "unknown"), 1)
        detector._update_lane_index("yellow", "white")
        detector._update_lane_index("yellow", "white")
        self.assertEqual(detector._update_lane_index("yellow", "white"), 0)

    def offset_lane(self, center):
        s = np.linspace(6.8, 9.5, 40)
        half = 3.5 / 2.0
        left = np.column_stack([s, np.full_like(s, center + half)])
        right = np.column_stack([s, np.full_like(s, center - half)])
        return left.tolist(), right.tolist(), {
            "rows": 40, "both": 40, "left": 40, "right": 40}

    def test_reacquire_rejects_a_whole_lane_jump(self):
        detector = self.make_detector()
        # Last reliable lane was centred on the car, 1 s ago.
        detector._center = None
        detector._held_rear = 0.0
        detector._held_t = 0.0
        left, right, stats = self.offset_lane(3.5)  # one lane to the left
        obs = detector._fit(left, right, stats, 1.0)
        self.assertFalse(obs.valid)
        self.assertEqual(obs.debug.get("reason"), "reassign_jump")

    def test_reacquire_rejects_left_lane_when_rear_offset_matches(self):
        # On a 15 m bend the left-lane model can have almost the same
        # rear-axle offset as the held right-lane model. The preview offset is
        # the missing signal: it is a whole lane away.
        detector = self.make_detector()
        detector._center = None
        detector._held_e = -0.54
        detector._held_rear = -0.03
        detector._held_t = 0.0
        s = np.linspace(6.8, 9.5, 40)
        e0, psi, kappa = 2.19, -0.111, -0.111
        ds = s - detector.reference_x
        center = e0 + math.tan(psi) * ds + 0.5 * kappa * ds * ds
        left = np.column_stack([s, center + 1.75]).tolist()
        right = np.column_stack([s, center - 1.75]).tolist()
        stats = {"rows": 40, "both": 40, "left": 40, "right": 40}
        obs = detector._fit(left, right, stats, 1.0)
        self.assertFalse(obs.valid)
        self.assertEqual(obs.debug.get("reason"), "reassign_jump")

    def test_reacquire_accepts_the_same_lane(self):
        detector = self.make_detector()
        detector._center = None
        detector._held_rear = 0.0
        detector._held_t = 0.0
        left, right, stats = self.offset_lane(0.0)
        obs = detector._fit(left, right, stats, 1.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, places=2)

    def test_jump_gate_only_runs_when_reacquiring(self):
        # While the lane is being tracked frame-to-frame there is no jump
        # limit; the short memory and EMA already smooth normal noise.
        detector = self.make_detector()
        detector._center = np.zeros(3)
        detector._last_valid_t = 0.9
        detector._last_conf = 0.5
        detector._held_rear = 0.0
        detector._held_t = 0.0
        left, right, stats = self.offset_lane(3.5)
        obs = detector._fit(left, right, stats, 1.0)
        self.assertTrue(obs.valid)


class DualLaneTests(unittest.TestCase):
    def make_detector(self):
        return LaneDetector(CameraModel(), lane_width=3.5, draw_debug=False)

    def test_start_centered_with_only_right_edge(self):
        detector = self.make_detector()
        s = np.linspace(6.8, 9.5, 40)
        right = np.column_stack([s, np.full_like(s, -1.75)])
        obs = detector._fit(
            [], right.tolist(),
            {"rows": 34, "both": 0, "left": 0, "right": len(right)},
            0.0, prior=np.zeros(3),
        )
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, delta=0.05)

    def test_dual_lane_ignores_adjacent_outer_line(self):
        detector = self.make_detector()
        bev = detector.bev
        mask = np.zeros((bev.rows, bev.cols), np.uint8)
        r_near = int(round(bev.row_of(6.8)))
        r_far = int(round(bev.row_of(9.5)))
        for row in range(r_far, r_near):
            # Ego-lane boundaries at +/-1.75 m, plus the left lane's outer
            # line at +3.5 m. The row tracker must stay on the ego lane.
            for y in (1.75, -1.75, 3.5):
                mask[row, int(round(bev.col_of(y)))] = 255
        left, right, stats = detector._track(mask, np.zeros(3))
        obs = detector._fit(left, right, stats, 0.0, np.zeros(3))
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, delta=0.08)
        self.assertAlmostEqual(obs.debug["width"], 3.5, delta=0.15)


class LaneTrackTests(unittest.TestCase):
    def test_row_tracking_on_synthetic_mask(self):
        detector = LaneDetector(CameraModel(), lane_width=4.0, draw_debug=False)
        bev = detector.bev
        mask = np.zeros((bev.rows, bev.cols), np.uint8)
        r_near = int(round(bev.row_of(6.8)))
        r_far = int(round(bev.row_of(9.5)))
        for row in range(r_far, r_near):
            for y in (2.0, -2.0):
                mask[row, int(round(bev.col_of(y)))] = 255
        left, right, stats = detector._track(mask)
        self.assertGreaterEqual(len(left), 20)
        self.assertGreaterEqual(len(right), 20)
        obs = detector._fit(left, right, stats, 0.0)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, delta=0.08)
        self.assertGreater(obs.confidence, 0.7)


if __name__ == "__main__":
    unittest.main()


class BootstrapTests(unittest.TestCase):
    def setUp(self):
        self.detector = LaneDetector(CameraModel(), lane_width=4.0, draw_debug=False)
        self.bev = self.detector.bev
        self.valid = self.bev.valid_mask()

    def mask_curve(self, radius=15.0, sides=(2.0,)):
        mask = np.zeros((self.bev.rows, self.bev.cols), np.uint8)
        s = np.arange(6.8, 10.51, 0.1)
        rows = np.rint(self.bev.row_of(s)).astype(int)
        for offset in sides:
            # Boundaries are offset normal to the centreline, i.e. concentric
            # circles of radius R + offset for a right-hand curve.
            y = np.sqrt((radius + offset) ** 2 - s ** 2) - radius
            cols = np.rint(self.bev.col_of(y)).astype(int)
            for d in range(-2, 3):
                cc = cols + d
                inside = ((cc >= 0) & (cc < self.bev.cols)
                          & (rows >= 0) & (rows < self.bev.rows))
                mask[rows[inside], cc[inside]] = 255
        return mask

    def test_bootstrap_straight_both_sides(self):
        mask = np.zeros((self.bev.rows, self.bev.cols), np.uint8)
        rows = np.rint(self.bev.row_of(np.arange(6.8, 10.51, 0.1))).astype(int)
        for offset in (2.0, -2.0):
            cols = np.rint(self.bev.col_of(np.full(rows.shape, offset))).astype(int)
            for d in range(-2, 3):
                mask[rows, cols + d] = 255
        prior = self.detector._bootstrap(mask, self.valid, 0.0)
        self.assertIsNotNone(prior)
        self.assertAlmostEqual(np.polyval(prior, 7.0), 0.0, delta=0.2)
        self.assertAlmostEqual(np.polyval(np.polyder(prior), 7.0), 0.0, delta=0.1)
        self.assertAlmostEqual(2.0 * prior[0], 0.0, delta=0.02)

    def test_bootstrap_curve_single_visible_side(self):
        mask = self.mask_curve(radius=15.0, sides=(2.0,))
        prior = self.detector._bootstrap(mask, self.valid, 0.0)
        self.assertIsNotNone(prior)
        self.assertAlmostEqual(np.polyval(prior, 7.0), -1.73, delta=0.3)
        self.assertAlmostEqual(np.polyval(np.polyder(prior), 7.0), -0.527, delta=0.15)
        self.assertAlmostEqual(2.0 * prior[0], -1.0 / 15.0, delta=0.01)

    def test_track_and_fit_after_bootstrap_on_curve(self):
        mask = self.mask_curve(radius=15.0, sides=(2.0,))
        prior = self.detector._bootstrap(mask, self.valid, 0.0)
        left, right, stats = self.detector._track(mask, prior)
        self.assertGreater(len(left), 15)
        obs = self.detector._fit(left, right, stats, 0.0, prior)
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, -1.73, delta=0.25)
        self.assertGreater(obs.confidence, 0.4)

    def test_bootstrap_large_misalignment(self):
        s = np.arange(7.0, 10.01, 0.1)
        e0, psi0, k0 = -3.3, -0.7, -1.0 / 15.0
        ds = s - 7.0
        center = e0 + math.tan(psi0) * ds + 0.5 * k0 * ds * ds
        mask = np.zeros((self.bev.rows, self.bev.cols), np.uint8)
        rows = np.rint(self.bev.row_of(s)).astype(int)
        cols = np.rint(self.bev.col_of(center + 2.0)).astype(int)
        for d in range(-2, 3):
            cc = cols + d
            inside = ((cc >= 0) & (cc < self.bev.cols)
                      & (rows >= 0) & (rows < self.bev.rows))
            mask[rows[inside], cc[inside]] = 255
        prior = self.detector._bootstrap(mask, self.valid, 0.0)
        self.assertIsNotNone(prior)
        self.assertAlmostEqual(np.polyval(prior, 7.0), e0, delta=0.45)
        self.assertAlmostEqual(np.polyval(np.polyder(prior), 7.0),
                               math.tan(psi0), delta=0.15)

    def test_single_line_side_is_inferred_from_prior(self):
        # Even if the tracker calls this line "right", the prior says the lane
        # centre is to its left.
        s = np.linspace(6.8, 9.5, 40)
        line = np.column_stack([s, np.full_like(s, 2.0)])
        obs = self.detector._fit(
            [], line.tolist(),
            {"rows": 34, "both": 0, "left": 0, "right": len(line)}, 0.0,
            prior=np.array([0.0, 0.0, 0.0]))
        self.assertTrue(obs.valid)
        self.assertAlmostEqual(obs.e, 0.0, delta=0.1)

    def test_mark_kind_leaves_style_unclassified(self):
        # Style is not callable yet: the fill it would use depends on how the
        # markings happen to be tessellated, not on whether they are dashed.
        for cover in ((100, 88, 0), (100, 77, 77), (100, 54, 0), (100, 5, 0)):
            self.assertEqual(LaneDetector._mark_kind(None, cover, [])[0], "unknown")
        self.assertEqual(LaneDetector._mark_kind(None, None, [])[0], "unknown")

    def test_mark_kind_reports_colour(self):
        # A white boundary carries no yellow at all; a centre line is inked in
        # yellow on its dash, so any real yellow share is enough.
        self.assertEqual(LaneDetector._mark_kind(None, (100, 96, 0), [])[1], "white")
        self.assertEqual(LaneDetector._mark_kind(None, (100, 80, 80), [])[1], "yellow")
        self.assertEqual(LaneDetector._mark_kind(None, (100, 80, 20), [])[1], "yellow")

    def test_mark_fill_pools_over_frames(self):
        history = []
        for inked in (55, 0, 55, 0):
            LaneDetector._mark_kind(None, (55, inked, 0), history)
        _, _, fill = LaneDetector._mark_kind(None, (55, 0, 0), history)
        self.assertLess(fill, 0.6)
