"""Regression tests for the generated Webots world.

The road segments are Webots `Road` PROTOs. When a segment's `lines` field is
an empty list, Road.proto treats the missing entry as "use the default" and
draws its own white dashed line down the middle of the road. That line is not
in track.json, is not in the exporter, and sat 1 mm below our own centre line,
so the centre appeared to alternate between white and yellow. These tests pin
the explicit `none` line that suppresses it.
"""

import importlib.util
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from eval.track import Track  # noqa: E402


def _load_gen_track():
    path = ROOT / "tools" / "gen_track.py"
    spec = importlib.util.spec_from_file_location("gen_track", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gen_track = _load_gen_track()


class WorldGenerationTests(unittest.TestCase):
    def setUp(self):
        self.world = gen_track.build_world(Track.load())

    def _solids(self):
        return re.split(r"\n(?=Solid \{)", self.world)

    def _colours(self, name_pattern):
        found = set()
        for block in self._solids():
            if not re.search(name_pattern, block):
                continue
            match = re.search(r"diffuseColor ([\d.]+ [\d.]+ [\d.]+)", block)
            if match:
                found.add(match.group(1))
        return found

    def test_road_segments_suppress_the_proto_line(self):
        # An empty `lines` list is what made Road.proto paint the white line.
        self.assertNotIn("lines [ ]", self.world)
        self.assertEqual(
            self.world.count('lines [ RoadLine { type "none" } ]'), 4)
        self.assertIn('EXTERNPROTO "../protos/road/RoadLine.proto"',
                      self.world)

    def test_centre_line_is_yellow(self):
        self.assertEqual(self._colours(r'name "lane_center_\d+"'),
                         {"1.0 0.72 0.05"})

    def test_boundary_lines_are_white(self):
        self.assertEqual(self._colours(r'name "lane_(left|right)_\d+"'),
                         {"0.95 0.95 0.90"})

    def test_markings_do_not_emit_specular_highlights(self):
        # A white specular highlight washes a thin yellow line out at the
        # shallow angles the camera sees it from.
        for block in self._solids():
            if re.search(r'name "lane_(left|right|center)_\d+"', block):
                self.assertIn("specularColor 0 0 0", block)


if __name__ == "__main__":
    unittest.main()
