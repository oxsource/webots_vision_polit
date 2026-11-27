import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import LaneObservation  # noqa: E402
from perception.radar import (RadarFusion, RadarTarget, apply_follow_tuning,  # noqa: E402
                              parse_targets)
from perception.tracking import TrackedObstacle  # noqa: E402

CONFIG = {
    "enabled": True,
    "mount_x": 3.2,
    "target_center_offset_m": 1.35,
    "target_overhang_m": 0.35,
    "range_bias_m": 0.08,
    "lateral_sign": -1.0,
    "min_range_m": 2.0,
    "max_range_m": 80.0,
    "gate_range_m": 3.0,
    "gate_lateral_m": 2.0,
    "path_margin_m": 0.25,
    "rate_alpha": 0.3,
    "coast_s": 0.3,
    "ttc_min_closing_mps": 0.5,
    "extra_width_m": 1.8,
    "confirm_mono_cars": True,
}


def lane():
    return LaneObservation(valid=True, e=0.0, psi=0.0, kappa=0.0,
                           confidence=0.9, reference_x=7.0)


def track(forward=20.5, lateral=0.0, rate=0.0, missed=0.0):
    return TrackedObstacle(
        track_id=7, kind="car", forward=forward, lateral=lateral, width=1.8,
        confidence=0.9, range_rate=rate, missed_s=missed, last_seen=0.0)


def target_for(forward, lateral=0.0, speed=0.0, power=-40.0):
    """Radar target that converts to the requested rear-face gap/lateral."""
    distance = forward - 1.58
    azimuth = -math.asin(lateral / distance)
    return RadarTarget(distance, speed, azimuth, power)


class ParseTests(unittest.TestCase):
    def test_valid_targets_and_nan_filter(self):
        payload = {"targets": [[20.0, 1.0, 0.02, -50.0],
                               [21.0, float("nan"), 0.0, -50.0],
                               [-1.0, 0.0, 0.0, -40.0],
                               [22.0, 0.0, 0.0, -40.0]]}
        targets = parse_targets(payload)
        self.assertEqual([round(t.distance) for t in targets], [20, 22])

    def test_missing_or_bad_payload(self):
        self.assertEqual(parse_targets(None), [])
        self.assertEqual(parse_targets({}), [])
        self.assertEqual(parse_targets({"targets": "nope"}), [])
        self.assertEqual(parse_targets({"targets": [["x"]]}), [])

    def test_target_cap(self):
        payload = {"targets": [[float(d), 0.0, 0.0] for d in range(10, 30)]}
        self.assertEqual(len(parse_targets(payload, max_targets=5)), 5)


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.fusion = RadarFusion(CONFIG)

    def test_forward_uses_bbox_centre_bias(self):
        forward, lateral = self.fusion.to_ego(RadarTarget(18.92, 0.0, 0.0, -40))
        self.assertAlmostEqual(forward, 20.5, places=6)
        self.assertAlmostEqual(lateral, 0.0, places=6)

    def test_azimuth_is_positive_right(self):
        _, lateral = self.fusion.to_ego(RadarTarget(20.0, 0.0, 0.05, -40))
        self.assertLess(lateral, 0.0)  # +Y is left, so positive azimuth -> right

    def test_range_gates(self):
        # Disable the confirmation rule so this isolates the association gate.
        fusion = RadarFusion({**CONFIG, "confirm_mono_cars": False})
        tracks = [track(forward=20.5)]
        far = [RadarTarget(18.92 + 40.0, 0.0, 0.0, -40.0)]
        fused, debug = fusion.update(far, tracks, lane(), 3.5, 0.0)
        self.assertEqual(debug["matched"], 0)
        self.assertIs(fused[0], tracks[0])
        self.assertEqual(fused[0].source, "mono")


class FusionTests(unittest.TestCase):
    def test_matched_track_takes_radar_longitudinal_state(self):
        fusion = RadarFusion(CONFIG)
        tracks = [track(forward=20.5, rate=0.0, missed=0.4)]
        targets = [target_for(21.0, speed=1.5)]
        fused, debug = fusion.update(targets, tracks, lane(), 3.5, 0.0)
        self.assertEqual(len(fused), 1)
        item = fused[0]
        self.assertAlmostEqual(item.forward, 21.0, places=6)
        self.assertAlmostEqual(item.range_rate, 1.5, places=6)
        self.assertEqual(item.source, "fusion")
        self.assertEqual(item.missed_s, 0.0)
        self.assertEqual(debug["matched"], 1)
        self.assertEqual(debug["leader_source"], "fusion")

    def test_rate_filter_is_exponential(self):
        fusion = RadarFusion(CONFIG)
        tracks = [track(forward=20.5)]
        fused, _ = fusion.update([target_for(21.0, speed=2.0)], tracks,
                                 lane(), 3.5, 0.0)
        self.assertAlmostEqual(fused[0].range_rate, 2.0, places=6)
        fused, _ = fusion.update([target_for(21.0, speed=0.0)], tracks,
                                 lane(), 3.5, 0.05)
        self.assertAlmostEqual(fused[0].range_rate, 1.4, places=6)

    def test_unmatched_in_path_target_becomes_radar_only(self):
        fusion = RadarFusion(CONFIG)
        fused, debug = fusion.update([target_for(20.0, lateral=0.5)],
                                     [], lane(), 3.5, 0.0)
        self.assertEqual(len(fused), 1)
        self.assertEqual(fused[0].source, "radar")
        self.assertEqual(fused[0].kind, "unknown")
        self.assertGreaterEqual(fused[0].track_id, 10000)
        self.assertEqual(debug["radar_only"], 1)

    def test_unmatched_off_lane_target_is_dropped(self):
        fusion = RadarFusion(CONFIG)
        fused, _ = fusion.update([target_for(20.0, lateral=4.0)],
                                 [], lane(), 3.5, 0.0)
        self.assertEqual(fused, [])

    def test_radar_only_track_keeps_one_id_across_frames(self):
        fusion = RadarFusion(CONFIG)
        first, _ = fusion.update([target_for(20.0)], [], lane(), 3.5, 0.0)
        second, _ = fusion.update([target_for(20.3)], [], lane(), 3.5, 0.05)
        self.assertEqual(len(first), 1)
        self.assertEqual(len(second), 1)
        self.assertEqual(second[0].track_id, first[0].track_id)
        self.assertEqual(second[0].hits, 2)

    def test_unconfirmed_mono_car_is_dropped_when_radar_sees_targets(self):
        fusion = RadarFusion(CONFIG)
        tracks = [track(forward=25.0)]
        fused, _ = fusion.update([target_for(22.0)], tracks, lane(), 3.5, 0.0)
        self.assertTrue(all(item.forward < 24.0 for item in fused))

    def test_mono_car_is_kept_when_radar_has_no_targets(self):
        fusion = RadarFusion(CONFIG)
        tracks = [track(forward=25.0)]
        fused, _ = fusion.update([], tracks, lane(), 3.5, 0.0)
        self.assertEqual(len(fused), 1)
        self.assertEqual(fused[0].source, "mono")

    def test_cone_is_kept_without_radar_confirmation(self):
        fusion = RadarFusion(CONFIG)
        cone = track(forward=25.0)
        cone.kind = "cone"
        fused, _ = fusion.update([target_for(22.0)], [cone], lane(), 3.5, 0.0)
        self.assertTrue(any(item.kind == "cone" for item in fused))

    def test_second_return_next_to_fused_is_not_duplicated(self):
        fusion = RadarFusion(CONFIG)
        tracks = [track(forward=20.5)]
        targets = [target_for(20.5), target_for(21.0, lateral=0.2)]
        fused, _ = fusion.update(targets, tracks, lane(), 3.5, 0.0)
        self.assertEqual(len(fused), 1)
        self.assertEqual(fused[0].source, "fusion")

    def test_radar_only_track_coasts_then_expires(self):
        fusion = RadarFusion(CONFIG)
        fusion.update([target_for(20.0)], [], lane(), 3.5, 0.0)
        kept = 0
        for step in range(1, 9):
            fused, _ = fusion.update([], [], lane(), 3.5, step * 0.05)
            kept = len(fused)
        self.assertEqual(kept, 0)  # more than 0.3 s without a target

    def test_ttc_from_closing_leader(self):
        fusion = RadarFusion(CONFIG)
        fused, debug = fusion.update([target_for(20.0, speed=-2.0)],
                                     [track(forward=20.0)], lane(), 3.5, 0.0)
        self.assertEqual(len(fused), 1)
        self.assertAlmostEqual(debug["ttc_s"], 10.0, places=3)

    def test_follow_tuning_widens_hold_only_when_radar_enabled(self):
        config = {"radar": {"enabled": True, "follow_hold_gap_margin_m": 2.5},
                  "following": {"min_gap_m": 10.0, "hold_gap_margin_m": 1.0}}
        apply_follow_tuning(config)
        self.assertAlmostEqual(config["following"]["hold_gap_margin_m"], 2.5)
        self.assertAlmostEqual(config["following"]["min_gap_m"], 10.0)
        config = {"radar": {"enabled": False, "follow_hold_gap_margin_m": 2.5},
                  "following": {"hold_gap_margin_m": 1.0}}
        apply_follow_tuning(config)
        self.assertAlmostEqual(config["following"]["hold_gap_margin_m"], 1.0)

    def test_disabled_returns_input_unchanged(self):
        fusion = RadarFusion({"enabled": False})
        tracks = [track()]
        fused, debug = fusion.update([target_for(20.0)], tracks, lane(), 3.5, 0.0)
        self.assertIs(fused, tracks)
        self.assertEqual(debug, {})


if __name__ == "__main__":
    unittest.main()
