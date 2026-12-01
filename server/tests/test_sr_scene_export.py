import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server"))
sys.path.insert(0, str(ROOT / "server" / "src"))

from tools.sr_scene_export import (  # noqa: E402
    ROAD_PROFILE, TracedRoad, _align_headings, _model_extent, _resample,
    _spline_smooth, export, load_lane_reference, place_props,
    props_clear_of_road, props_from_blocks, read_run_meta, seen_block_ids,
    write_index,
)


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

    def seed_cells(self, trace: TracedRoad, points, n: int = 5) -> None:
        """Fill the trace grid directly so ordering can be tested in isolation.

        ``_cells`` stores per-cell sums, not averages, so a cell means
        ``(x*n, y*n, cos*n, sin*n, n)`` exactly like ``_mark`` leaves it.
        """
        for x, y, heading in points:
            key = (int(math.floor(x / trace.cell)),
                   int(math.floor(y / trace.cell)))
            trace._cells[key] = [x * n, y * n, math.cos(heading) * n,
                                 math.sin(heading) * n, float(n)]

    def test_resample_preserves_fitted_fields_and_uniform_spacing(self):
        # A 1 cm step with a heading change is an effective curvature of
        # metres^-1; sweeping the +6.2 m profile edge over it folds the edge
        # back across the road. The fit must come out at a uniform step.
        fitted = [[0.0, 0.0, 0.10, 5.0, 0.02],
                  [0.01, 0.0, 0.13, 5.0, 0.02],
                  [1.0, 0.0, 0.10, 5.0, 0.02]]
        out = _resample(fitted, 0.5)
        self.assertEqual(len(out[0]), 5)  # x, y, heading, n, kappa
        self.assertGreaterEqual(len(out), 3)
        for a, b in zip(out, out[1:]):
            step = math.hypot(b[0] - a[0], b[1] - a[1])
            self.assertAlmostEqual(step, 0.5, places=2)

    def test_trace_keeps_drifted_lookahead_out_of_the_centreline(self):
        # A lane model that reaches metres to the side on a bend must not be
        # averaged in: the bin keeps the sample closest to the car's track.
        trace = TracedRoad(7.0)
        self.seed_cells(trace, [(i * 0.5, 0.0, 0.0) for i in range(41)])
        self.seed_cells(trace, [(i * 0.5, 1.5, 0.0) for i in range(41)], n=1)
        segs = trace.segments([[-5.0, 0.0], [35.0, 0.0]])
        self.assertEqual(len(segs), 1)
        self.assertLess(max(abs(p[1]) for p in segs[0]), 0.2)

    def test_trace_drops_two_point_fragments(self):
        trace = TracedRoad(7.0)
        self.seed_cells(trace, [(i * 0.5, 0.0, 0.0) for i in range(41)])
        # Two isolated cells well past the main line: ordering debris, not road.
        self.seed_cells(trace, [(30.0, 0.0, 0.0), (30.5, 0.0, 0.0)])
        segs = trace.segments([[-5.0, 0.0], [35.0, 0.0]])
        self.assertEqual(len(segs), 1)

    def test_trace_splits_at_a_real_hole(self):
        trace = TracedRoad(7.0)
        self.seed_cells(trace, [(i * 0.5, 0.0, 0.0) for i in range(21)])
        self.seed_cells(trace, [(15.0 + i * 0.5, 0.0, 0.0) for i in range(21)])
        segs = trace.segments([[-5.0, 0.0], [35.0, 0.0]])
        self.assertEqual(len(segs), 2)

    def test_trace_removes_isolated_lateral_spikes(self):
        # One bin where the lane model jumped 2 m sideways must not survive as
        # a kink in the rendered ribbon; the median filter along the road
        # replaces it with its neighbours.
        trace = TracedRoad(7.0)
        points = [(i * 0.5, 0.0, 0.0) for i in range(41)]
        points[20] = (10.0, 2.0, 0.0)
        self.seed_cells(trace, points)
        segs = trace.segments([[-5.0, 0.0], [35.0, 0.0]])
        self.assertEqual(len(segs), 1)
        self.assertLess(max(abs(p[1]) for p in segs[0]), 0.5)

    def test_trace_stays_joined_across_a_lateral_wobble(self):
        # Every arc-length bin is observed; the lane model just wanders 3 m
        # sideways on the bend. That is noise, not a hole, and used to split
        # one road into two pieces because the split tested point distance.
        trace = TracedRoad(7.0)
        points = [(i * 0.5, 0.0, 0.0) for i in range(21)]
        points += [(10.0 + i * 0.5, 3.0, 0.0) for i in range(21)]
        self.seed_cells(trace, points)
        segs = trace.segments([[-5.0, 0.0], [35.0, 0.0]])
        self.assertEqual(len(segs), 1)

    def test_export_records_the_world_in_meta(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record()])
            (run / "run.json").write_text(
                json.dumps({"world": "track.wbt"}), encoding="utf-8")
            self.assertEqual(read_run_meta(run)["world"], "track.wbt")
            out = root / "out"
            export(run, out, road="map")
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            self.assertEqual(scene["meta"]["world"], "track.wbt")

    def test_index_lists_the_exported_run_first(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, world in (("run_20260101-000000", "track.wbt"),
                                ("run_20260102-000000", "track_obstacle.wbt")):
                run = root / name
                run.mkdir()
                meta = {"frames": 1, "road_source": "sensor", "world": world}
                (run / "scene.json").write_text(
                    json.dumps({"meta": meta}), encoding="utf-8")
            write_index(root, preferred="run_20260101-000000")
            index = json.loads((root / "index.json").read_text(encoding="utf-8"))
            self.assertEqual(index["runs"][0]["run"], "run_20260101-000000")
            self.assertEqual(index["runs"][0]["world"], "track.wbt")

    def test_export_minimal_scene(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record()])
            out = root / "out"
            summary = export(run, out, road="map")
            self.assertEqual(summary["frames"], 1)
            self.assertEqual(summary["images"], 1)
            self.assertEqual(summary["road_source"], "map")
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            self.assertEqual(scene["version"], 1)
            self.assertFalse(scene["meta"]["truth_fed_back"])
            self.assertGreater(len(scene["static"]["centerline"]), 100)
            self.assertEqual(len(scene["static"]["road_left"]),
                             len(scene["static"]["centerline"]))
            self.assertEqual(len(scene["static"]["shoulder_left"]),
                             len(scene["static"]["centerline"]))
            self.assertIn("camera_hfov_rad", scene["meta"]["sensors"])
            # The viewer draws the ego with this kit model, not a box.
            self.assertEqual(scene["meta"]["ego_model"], "veiculos/caminhao")
            self.assertAlmostEqual(scene["meta"]["ego_length_m"], 4.6)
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

    def test_export_copies_the_surround_bev(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record()])
            (run / "surround").mkdir()
            (run / "surround" / "000001.jpg").write_bytes(b"\xff\xd8\xff\xd9")
            out = root / "out"
            summary = export(run, out, road="map")
            self.assertEqual(summary["surround_images"], 1)
            self.assertTrue((out / "surround" / "000001.jpg").exists())
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            self.assertEqual(scene["frames"][0]["surround"],
                             "surround/000001.jpg")

    def test_stride_keeps_first_sample(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, [record(1, 0.05), record(2, 0.10)])
            scene_path = root / "out" / "scene.json"
            summary = export(run, root / "out", stride=2)
            self.assertEqual(summary["frames"], 1)
            scene = json.loads(scene_path.read_text(encoding="utf-8"))
            self.assertEqual(scene["frames"][0]["seq"], 1)

    def test_sensor_road_is_built_from_lane_model_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Long enough that the car drives through the 7-12 m look-ahead
            # instead of leaving the whole trace ahead of its own path.
            rows = [record(seq=i + 1, sim_time=0.05 * i, x=10.0 + 0.5 * i, y=20.0)
                    for i in range(40)]
            run = self.write_run(root, rows)
            out = root / "out"
            summary = export(run, out)
            self.assertEqual(summary["road_source"], "sensor")
            self.assertGreater(summary["road_cells"], 0)
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            static = scene["static"]
            # No map geometry may leak into sensor mode.
            self.assertNotIn("centerline", static)
            self.assertNotIn("road_left", static)
            self.assertEqual(static["road_source"], "sensor")
            segs = static["traced"]["segments"]
            self.assertTrue(segs)
            points = [p for seg in segs for p in seg]
            self.assertGreaterEqual(len(points), 5)
            # Straight lane, e=psi=kappa=0: the centreline must stay on y=20
            # and advance with the car, ordered by arc length.
            for point in points:
                self.assertAlmostEqual(point[1], 20.0, places=1)
                self.assertAlmostEqual(point[4], 0.0, places=2)  # curvature
            xs = [p[0] for p in points]
            self.assertEqual(xs, sorted(xs))
            self.assertGreater(max(xs), 25.0)

    def test_sensor_road_preserves_bend_curvature(self):
        """The local fit must keep a constant-radius bend, not flatten it."""
        radius = 15.0
        ref = load_lane_reference()
        # A car centred in a 15 m bend does not see the lane centre straight
        # ahead: at reference_x the centre sits R*(1-cos(ref/R)) to the side
        # and the lane heading is ref/R off. Feeding e=psi=0 would describe a
        # straight lane and the fixture, not the fit, would be wrong.
        dtheta = ref / radius
        e = radius * (1.0 - math.cos(dtheta))
        psi = dtheta
        rows = []
        # 40 m of bend: the fit reads curvature from a smoothed heading, and a
        # short segment is all edge, which flattens the estimate at both ends.
        for i in range(80):
            s = i * 0.5
            ang = s / radius
            rec = record(seq=i + 1, sim_time=0.05 * i,
                         x=radius * math.sin(ang),
                         y=radius * (1.0 - math.cos(ang)), yaw=ang)
            dbg = rec["control"]["debug"]
            dbg["kappa"] = 1.0 / radius
            dbg["ego_lane"] = {"valid": True, "e": e, "psi": psi,
                               "confidence": 0.9}
            rows.append(rec)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self.write_run(root, rows)
            out = root / "out"
            export(run, out)
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            segs = scene["static"]["traced"]["segments"]
            self.assertTrue(segs)
            seg = max(segs, key=len)
            # Every reconstructed point must lie on the true arc.
            for point in seg[2:-2]:
                radial = abs(math.hypot(point[0], point[1] - radius) - radius)
                self.assertLess(radial, 0.5)
            body = sorted(p[4] for p in seg[2:-2])
            median = body[len(body) // 2]
            self.assertGreater(median, 0.060)
            self.assertLess(median, 0.075)

    def test_props_keep_clear_of_the_carriageway(self):
        seg = [[i * 0.5, 0.0, 0.0, 5.0, 0.0] for i in range(200)]
        props = place_props([seg], seed=7)
        self.assertTrue(props)
        kinds = {p["kind"] for p in props}
        self.assertIn("building", kinds)
        self.assertIn("tree", kinds)
        # Road surface is swept, not tiled: no prop may sit on the lane.
        self.assertNotIn("road", kinds)
        for prop in props:
            self.assertGreater(abs(prop["y"]), 1.75)
            self.assertGreater(prop["scale"], 0.0)
            self.assertTrue(prop["model"])

    def test_headings_follow_the_position_tangent(self):
        # An offset strip is only straight if the swept heading matches the
        # direction the points move; a 5 deg mismatch pushed the 1.75 m line
        # ~0.18 m sideways on a bend.
        seg = [[0.0, 0.0, 3.0, 1.0, 0.0],
               [0.5, 0.1, 3.0, 1.0, 0.0],
               [1.0, 0.4, 3.0, 1.0, 0.0],
               [1.5, 0.9, 3.0, 1.0, 0.0],
               [2.0, 1.6, 3.0, 1.0, 0.0]]
        out = _align_headings(seg, 2)
        self.assertEqual([p[:2] for p in out], [p[:2] for p in seg])
        for i, point in enumerate(out):
            lo = max(0, i - 2)
            hi = min(len(seg) - 1, i + 2)
            expected = math.atan2(seg[hi][1] - seg[lo][1],
                                  seg[hi][0] - seg[lo][0])
            self.assertAlmostEqual(point[2], expected, places=4)

    def markings(self, left, right):
        return {"left": ["unknown", left, 0.5],
                "right": ["unknown", right, 0.5]}

    def test_lane_assignment_anchors_the_road_to_the_right_lane(self):
        # When the ego is in the left lane its lane model sits one lane to
        # the left. The 7 m profile is anchored to the right-lane centre, so
        # the sample must be shifted back; otherwise the road jumps a lane.
        trace = TracedRoad(7.0, lane_width=3.5)
        lane = {"markings": self.markings("white", "yellow")}
        for _ in range(3):
            trace._lane_of(lane)
        self.assertEqual(trace._lane_index, 1)
        trace.add(0.0, 3.5, 0.0, {"valid": True, "e": 0.0, "psi": 0.0,
                                  "kappa": 0.0, **lane})
        cells = trace.cells()
        self.assertTrue(cells)
        self.assertLess(max(abs(c[1]) for c in cells), 0.3)

    def test_lane_assignment_needs_three_frames(self):
        trace = TracedRoad(7.0, lane_width=3.5)
        lane = {"markings": self.markings("white", "yellow")}
        self.assertEqual(trace._lane_of(lane), 0)
        self.assertEqual(trace._lane_of(lane), 0)
        self.assertEqual(trace._lane_of(lane), 1)
        # Unknown colour must not reset or flip the assignment.
        self.assertEqual(
            trace._lane_of({"markings": self.markings("unknown", "unknown")}), 1)

    def test_spline_smooth_removes_curvature_spikes(self):
        # A millimetre-scale zigzag is an implausible curvature of ~1 1/m; the
        # global spline must flatten it while leaving the road where it was.
        zig = [[i * 0.5, 0.06 * (1 if i % 2 else -1), 0.0, 3.0, 0.0]
               for i in range(40)]
        out = _spline_smooth(zig, 1.0)
        self.assertEqual(len(out), len(zig))
        self.assertEqual(len(out[0]), 5)

        def worst_kappa(points):
            worst = 0.0
            for i in range(1, len(points) - 1):
                a = math.atan2(points[i][1] - points[i - 1][1],
                               points[i][0] - points[i - 1][0])
                b = math.atan2(points[i + 1][1] - points[i][1],
                               points[i + 1][0] - points[i][0])
                worst = max(worst, abs(((b - a + math.pi) % (2 * math.pi))
                                       - math.pi) / 0.5)
            return worst

        self.assertLess(worst_kappa(out), 0.5 * worst_kappa(zig))
        self.assertLess(max(abs(p[1]) for p in out), 0.06)

    def test_road_profile_matches_the_lane(self):
        profile = ROAD_PROFILE
        offsets = [o for o, _, kind in profile if kind == "asphalt"]
        self.assertTrue(offsets)
        # Two lanes, 3.5 m each: the carriageway is 7 m wide, not 3.5. Drawing
        # only the ego lane made the road half as wide as the Webots one.
        self.assertAlmostEqual(max(offsets) - min(offsets), 7.0, places=3)
        # The ego lane is the right half: its outer edge sits 1.75 m right of
        # the axis, and the oncoming lane reaches 5.25 m left.
        self.assertAlmostEqual(min(offsets), -1.75, places=3)
        self.assertAlmostEqual(max(offsets), 5.25, places=3)
        # A centre line must sit on the axis between the two lanes.
        marking = [o for o, _, kind in profile if kind == "marking"]
        self.assertEqual(len(marking), 1)
        self.assertTrue(1.6 < marking[0] < 1.9)
        # It is a real 0.18 m band (track.json line_width), lifted clear of
        # the asphalt so it cannot z-fight into a wavy edge.
        mi = next(i for i, p in enumerate(profile) if p[2] == "marking")
        m_off, m_h, _ = profile[mi]
        n_off, _ = profile[mi + 1][:2]
        self.assertAlmostEqual(abs(m_off - n_off), 0.18, places=3)
        self.assertGreater(m_h, 0.02)
        for offset, height, kind in profile:
            self.assertLess(abs(offset), 9.0)
            self.assertLess(abs(height), 0.5)
            self.assertIn(kind, {"grass", "pavement", "kerb", "asphalt",
                                 "marking"})
        # Kerb must sit above the carriageway, otherwise it is not a kerb.
        kerb = [h for _, h, kind in profile if kind == "kerb"]
        self.assertTrue(kerb)
        self.assertGreater(max(kerb), min(h for _, h, k in profile
                                           if k == "asphalt"))

    def test_recognised_props_never_land_on_the_asphalt(self):
        # Ground-truth block coords vs a perception road can disagree when the
        # car drifts a lane on a curve; the road winning means the prop is
        # dropped, but a lamp on the verge is kept.
        seg = [[i * 0.5, 0.0, 0.0, 5.0, 0.0] for i in range(40)]
        def lamp(y):
            return {"kind": "lamp", "model": "mobiliario/poste_luz",
                    "x": 5.0, "y": y, "z": 0.0, "yaw": 0.0, "scale": 1.0,
                    "side": 0}
        on_lane = lamp(2.0)      # in the oncoming lane
        on_verge = lamp(6.5)     # beyond the pavement, on the grass
        far = lamp(20.0)
        kept, dropped = props_clear_of_road([on_lane, on_verge, far], [seg])
        self.assertEqual([p["y"] for p in dropped], [2.0])
        self.assertEqual({p["y"] for p in kept}, {6.5, 20.0})

    def test_props_are_deterministic(self):
        seg = [[i * 0.5, 0.0, 0.0, 5.0, 0.0] for i in range(200)]
        self.assertEqual(place_props([seg], seed=7), place_props([seg], seed=7))
        self.assertNotEqual(place_props([seg], seed=7),
                            place_props([seg], seed=8))

    def test_props_only_include_recognised_blocks(self):
        blocks = [
            {"id": 0, "kind": "building", "model": "residencial/casa_simples",
             "x": 1.0, "y": 2.0, "yaw": 0.0, "size": [10.0, 10.0, 8.0]},
            {"id": 1, "kind": "tree", "model": "vegetacao/buriti",
             "x": 3.0, "y": 4.0, "yaw": 0.0, "size": [4.0, 4.0, 7.0]},
        ]
        # Nothing seen -> nothing drawn. This is the whole point of the mode.
        self.assertEqual(props_from_blocks(blocks, set()), [])
        props = props_from_blocks(blocks, {1})
        self.assertEqual(len(props), 1)
        self.assertEqual(props[0]["model"], "vegetacao/buriti")
        self.assertEqual(props[0]["kind"], "tree")

    def test_prop_scale_fits_inside_the_recognised_box(self):
        blocks = [{"id": 0, "kind": "building",
                   "model": "residencial/casa_simples",
                   "x": 0.0, "y": 0.0, "yaw": 0.0, "size": [10.0, 10.0, 8.0]}]
        props = props_from_blocks(blocks, {0})
        self.assertEqual(len(props), 1)
        extent = _model_extent("residencial/casa_simples")
        if extent is None:
            self.skipTest("kit assets not downloaded")
        scale = props[0]["scale"]
        # Scaling by height alone made wide models wider than the box the
        # camera saw, and they reached into the carriageway.
        self.assertLessEqual(extent[0] * scale, 10.0 + 1e-2)
        self.assertLessEqual(extent[2] * scale, 10.0 + 1e-2)
        self.assertLessEqual(extent[1] * scale, 8.0 + 1e-2)

    def test_seen_block_ids_ignores_non_block_models(self):
        records = [
            {"recognitions": [
                {"id": 44, "model": "road"},
                {"id": 54, "model": "road line"},
                {"id": 7, "model": "mobiliario/poste_luz#12"},
                {"id": 8, "model": "comercial/mercado#3"},
                {"id": 9, "model": "vegetacao/buriti#oops"},
            ]},
            {},
        ]
        self.assertEqual(seen_block_ids(records), {12, 3})

    def test_sensor_road_skips_invalid_lane_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bad = record(seq=2, sim_time=0.10, x=10.5)
            bad["control"]["debug"]["ego_lane"] = {"valid": False,
                                                   "e": 0.0, "psi": 0.0}
            run = self.write_run(root, [record(seq=1, sim_time=0.05), bad])
            out = root / "out"
            export(run, out)
            scene = json.loads((out / "scene.json").read_text(encoding="utf-8"))
            traced = scene["static"]["traced"]
            # The invalid frame contributes nothing: no cell is seen twice.
            self.assertTrue(traced["cells"])
            self.assertEqual(max(c[3] for c in traced["cells"]), 1)


if __name__ == "__main__":
    unittest.main()
