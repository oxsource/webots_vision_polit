#!/usr/bin/env python3
"""Generate client/worlds/track.wbt from track/track.json.

The track is a closed stadium: two straights joined by two semicircles.
Road surfaces use the localized Webots traffic PROTOs, while the white lane
boundaries remain the original generated boxes so the perception input and
the server-side ground truth stay unchanged.

Usage:
    python3 tools/gen_track.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "server" / "src"))

from track import Track  # noqa: E402

WORLD_PATH = ROOT / "client" / "worlds" / "track.wbt"

SIGN_PROTOS = {
    "stop": "StopSign",
    "speed_limit": "SpeedLimitSign",
    "caution": "CautionSign",
    "yield": "YieldSign",
}


def line_solids(track: Track) -> list[str]:
    total = track.length
    spacing = 0.9
    length = 1.0
    half_lane = track.lane_width / 2.0
    count = int(math.floor(total / spacing))
    out: list[str] = []
    for side, label in ((1.0, "left"), (-1.0, "right")):
        for i in range(count):
            x, y, yaw, _ = track.pose(i * spacing)
            nx, ny = -math.sin(yaw), math.cos(yaw)
            px = x + side * half_lane * nx
            py = y + side * half_lane * ny
            name = f"lane_{label}_{i:03d}"
            out.append(
                "Solid {\n"
                f"  name \"{name}\"\n"
                f"  translation {px:.4f} {py:.4f} 0.011\n"
                f"  rotation 0 0 1 {yaw:.5f}\n"
                "  children [ Shape { appearance Appearance { material Material { "
                "diffuseColor 0.95 0.95 0.90 } } geometry Box { "
                f"size {length:.2f} {track.line_width:.2f} 0.02 }} }} ]\n"
                "}"
            )
    return out


def _pose_at(track: Track, s: float, side: str, offset: float) -> tuple[float, float, float]:
    x, y, yaw, _ = track.pose(s)
    lateral = offset if side == "left" else -offset
    nx, ny = -math.sin(yaw), math.cos(yaw)
    return x + lateral * nx, y + lateral * ny, yaw


def road_segments(track: Track) -> list[str]:
    road = track.scenery.get("road", {}) if isinstance(track.scenery, dict) else {}
    shoulder = float(road.get("shoulder_width", 0.2))
    sidewalk = float(road.get("sidewalk_width", 0.8))
    border_height = float(road.get("sidewalk_height", 0.15))
    lanes = max(1, int(road.get("number_of_lanes", 1)))
    width = track.lane_width + 2.0 * shoulder
    half = track.straight_length / 2.0
    radius = track.radius
    z = 0.005
    straight_common = (
        f"  width {width:.3f}\n"
        f"  numberOfLanes {lanes}\n"
        "  numberOfForwardLanes 1\n"
        "  lines [ ]\n"
        "  roadBorderHeight "
        f"{border_height:.3f}\n"
        "  startingRoadBorderWidth "
        f"{sidewalk:.3f}\n"
        "  endingRoadBorderWidth "
        f"{sidewalk:.3f}\n"
        "  rightBorder TRUE\n"
        "  leftBorder TRUE\n"
        "  rightBarrier FALSE\n"
        "  leftBarrier FALSE\n"
        "  pavementAppearance Pavement { colorOverride 0.35 0.35 0.35 }\n"
        "  speedLimit 8\n"
        "  castShadows TRUE\n"
    )
    curved_common = (
        f"  width {width:.3f}\n"
        f"  numberOfLanes {lanes}\n"
        "  numberOfForwardLanes 1\n"
        "  lines [ ]\n"
        "  roadBorderHeight "
        f"{border_height:.3f}\n"
        "  roadBorderWidth [ "
        f"{sidewalk:.3f} ]\n"
        "  rightBorder TRUE\n"
        "  leftBorder TRUE\n"
        "  rightBarrier FALSE\n"
        "  leftBarrier FALSE\n"
        "  pavementAppearance Pavement { colorOverride 0.35 0.35 0.35 }\n"
        "  speedLimit 8\n"
        "  castShadows TRUE\n"
    )
    return [
        "StraightRoadSegment {\n"
        f"  translation {-half:.4f} {radius:.4f} {z:.4f}\n"
        "  rotation 0 0 1 0\n"
        "  name \"road_top\"\n"
        f"{straight_common}"
        f"  length {track.straight_length:.3f}\n"
        "}",
        "CurvedRoadSegment {\n"
        f"  translation {half:.4f} 0 {z:.4f}\n"
        "  rotation 0 0 1 0\n"
        "  name \"road_right\"\n"
        f"{curved_common}"
        f"  curvatureRadius {radius:.3f}\n"
        f"  totalAngle {math.pi:.6f}\n"
        "  subdivision 24\n"
        "}",
        "StraightRoadSegment {\n"
        f"  translation {half:.4f} {-radius:.4f} {z:.4f}\n"
        f"  rotation 0 0 1 {math.pi:.6f}\n"
        "  name \"road_bottom\"\n"
        f"{straight_common}"
        f"  length {track.straight_length:.3f}\n"
        "}",
        "CurvedRoadSegment {\n"
        f"  translation {-half:.4f} 0 {z:.4f}\n"
        f"  rotation 0 0 1 {math.pi:.6f}\n"
        "  name \"road_left\"\n"
        f"{curved_common}"
        f"  curvatureRadius {radius:.3f}\n"
        f"  totalAngle {math.pi:.6f}\n"
        "  subdivision 24\n"
        "}",
    ]


def sign_blocks(track: Track) -> list[str]:
    scenery = track.scenery if isinstance(track.scenery, dict) else {}
    signs = scenery.get("signs", [])
    if not isinstance(signs, list):
        return []
    out: list[str] = []
    for index, spec in enumerate(signs):
        if not isinstance(spec, dict):
            continue
        kind = str(spec.get("type", "")).strip()
        proto = SIGN_PROTOS.get(kind)
        if proto is None:
            continue
        s = float(spec.get("s", 0.0))
        side = "left" if str(spec.get("side", "right")).lower() == "left" else "right"
        offset = float(spec.get("offset", 4.0))
        x, y, yaw = _pose_at(track, s, side, offset)
        rotation = yaw + math.pi
        height = float(spec.get("height", 2.0))
        lines = [
            f"{proto} {{",
            f"  translation {x:.4f} {y:.4f} 0.005",
            f"  rotation 0 0 1 {rotation:.5f}",
            f"  name \"sign_{kind}_{index:02d}\"",
            f"  height {height:.3f}",
        ]
        if kind == "speed_limit":
            speed = int(spec.get("speed", 30))
            lines.append(
                "  signBoards [ SpeedLimitPanel { "
                f"signImage \"../protos/traffic/textures/signs/us/speed_limit_{speed}.jpg\" "
                "translation 0.023 0 0 } ]"
            )
        elif kind == "caution":
            image = str(spec.get("image", "textures/signs/us/right_curve.jpg"))
            if not image.startswith("../protos/"):
                image = "../protos/traffic/" + image
            lines.append(
                "  signBoards [ CautionPanel { "
                f"signImage \"{image}\" translation 0 0 -0.17 }} ]"
            )
        lines.append("}")
        out.append("\n".join(lines))
    return out


def parking_blocks(track: Track) -> list[str]:
    scenery = track.scenery if isinstance(track.scenery, dict) else {}
    parking = scenery.get("parking", {})
    if not isinstance(parking, dict) or not parking.get("enabled", False):
        return []
    center = parking.get("center", [-10.0, 0.0])
    cx = float(center[0]) if len(center) > 0 else -10.0
    cy = float(center[1]) if len(center) > 1 else 0.0
    yaw = float(parking.get("yaw", 0.0))
    spaces = max(1, int(parking.get("spaces", 3)))
    length = float(parking.get("length", 4.8))
    width = float(parking.get("width", 2.4))
    lot_width = spaces * width
    c, s = math.cos(yaw), math.sin(yaw)
    tx = cx - (c * 0.5 * lot_width - s * 0.5 * length)
    ty = cy - (s * 0.5 * lot_width + c * 0.5 * length)

    out = [
        "Solid {\n"
        "  name \"parking_lot\"\n"
        f"  translation {cx:.4f} {cy:.4f} 0.006\n"
        f"  rotation 0 0 1 {yaw:.5f}\n"
        "  children [ Shape { appearance Appearance { material Material { "
        "diffuseColor 0.16 0.16 0.17 } } geometry Box { "
        f"size {lot_width + 1.0:.3f} {length + 1.0:.3f} 0.01 }} }} ]\n"
        "}",
        "ParkingLines {\n"
        f"  translation {tx:.4f} {ty:.4f} 0.014\n"
        f"  rotation 0 0 1 {yaw:.5f}\n"
        f"  numberOfCarParks {spaces}\n"
        f"  carParkLength {length:.3f}\n"
        f"  carParkWidth {width:.3f}\n"
        "  texture \"../protos/traffic/textures/parking_lines.png\"\n"
        "}",
    ]
    if not parking.get("cars", True):
        return out
    car_yaw = yaw + math.pi / 2.0
    for i in range(spaces):
        dx = (i + 0.5) * width - 0.5 * lot_width
        px = cx + c * dx
        py = cy + s * dx
        out.append(
            "Car {\n"
            f"  translation {px:.4f} {py:.4f} 0.4\n"
            f"  rotation 0 0 1 {car_yaw:.5f}\n"
            f"  name \"parked_car_{i:02d}\"\n"
            "  model \"parked car\"\n"
            "  controller \"<none>\"\n"
            "  synchronization FALSE\n"
            "  supervisor FALSE\n"
            "  window \"<none>\"\n"
            "  wheelbase 2.6\n"
            "  trackFront 1.55\n"
            "  trackRear 1.55\n"
            "  time0To100 8\n"
            "  maxVelocity 30\n"
            "  brakeCoefficient 700\n"
            "  boundingObject Group {\n"
            "    children [\n"
            "      Pose {\n"
            "        translation 1.35 0 0.55\n"
            "        children [ Box { size 3.4 1.5 0.6 } ]\n"
            "      }\n"
            "    ]\n"
            "  }\n"
            "  physics Physics {\n"
            "    density -1\n"
            "    mass 900\n"
            "    centerOfMass [ 1.35 0 0.55 ]\n"
            "  }\n"
            "}"
        )
    return out


def build_world(track: Track) -> str:
    parts = [
        "#VRML_SIM R2025a utf8",
        "# Generated by tools/gen_track.py from track/track.json. Do not edit by hand.",
        f"# {track.name}: two {track.straight_length:.0f} m straights, "
        f"{track.radius:.0f} m radius, {track.lane_width:.1f} m lane.",
        'EXTERNPROTO "../protos/VisionCar.proto"',
        'EXTERNPROTO "../protos/Car.proto"',
        'EXTERNPROTO "../protos/road/StraightRoadSegment.proto"',
        'EXTERNPROTO "../protos/road/CurvedRoadSegment.proto"',
        'EXTERNPROTO "../protos/appearances/Pavement.proto"',
        'EXTERNPROTO "../protos/traffic/StopSign.proto"',
        'EXTERNPROTO "../protos/traffic/SpeedLimitSign.proto"',
        'EXTERNPROTO "../protos/traffic/SpeedLimitPanel.proto"',
        'EXTERNPROTO "../protos/traffic/CautionSign.proto"',
        'EXTERNPROTO "../protos/traffic/CautionPanel.proto"',
        'EXTERNPROTO "../protos/traffic/YieldSign.proto"',
        'EXTERNPROTO "../protos/traffic/ParkingLines.proto"',
        "",
        "WorldInfo {",
        "  basicTimeStep 10",
        f"  title \"Vision Autopilot - {track.name}\"",
        "}",
        "",
        "Viewpoint {",
        "  position 0 -90 90",
        # Webots Viewpoint looks along its local +X axis.  This rotation aims
        # that axis at the origin with +Z up, giving a clear overview of the
        # whole stadium while the car's camera remains independent.
        "  orientation -0.3574067443365933 0.3574067443365933 0.8628562094610169 1.7177715174584016",
        "}",
        "",
        "Background {",
        "  skyColor [ 0.55 0.75 1 ]",
        "}",
        "",
        "DirectionalLight {",
        "  direction -0.3 0.4 -1",
        "  intensity 2",
        "}",
        "",
        "# Ground outside the road",
        "Solid {",
        "  name \"ground\"",
        "  translation 0 0 -0.1",
        f"  boundingObject Box {{ size {track.ground_x:.1f} {track.ground_y:.1f} 0.2 }}",
        "  children [",
        "    Shape {",
        "      appearance Appearance { material Material { diffuseColor 0.16 0.22 0.14 } }",
        f"      geometry Box {{ size {track.ground_x:.1f} {track.ground_y:.1f} 0.2 }}",
        "    }",
        "  ]",
        "}",
        "",
        "# Road surface and sidewalks (localized Webots traffic PROTOs)",
        *road_segments(track),
        "",
        "# Lane boundaries (solid white, single 4 m lane, unchanged geometry)",
        *line_solids(track),
        "",
        "# Parking area and parked vehicles",
        *parking_blocks(track),
        "",
        "# Roadside traffic signs",
        *sign_blocks(track),
        "",
        "VisionCar {",
        f"  translation {track.start_x:.3f} {track.start_y:.3f} 0.4",
        f"  rotation 0 0 1 {track.start_yaw:.5f}",
        "  controller \"autopilot\"",
        "}",
        "",
    ]
    return "\n".join(parts)


def main() -> None:
    track = Track.load()
    WORLD_PATH.parent.mkdir(parents=True, exist_ok=True)
    WORLD_PATH.write_text(build_world(track), encoding="utf-8")
    print(
        f"wrote {WORLD_PATH} ({WORLD_PATH.stat().st_size} bytes, "
        f"lap {track.length:.2f} m)"
    )


if __name__ == "__main__":
    main()
