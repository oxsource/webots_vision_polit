#!/usr/bin/env python3
"""Generate client/worlds/track.wbt from track/track.json.

The track is a closed stadium: two straights joined by two semicircles.
Road surfaces use the localized Webots traffic PROTOs; lane markings are
simple generated boxes so the visual lines, lane geometry and server-side
lane-aware ground truth all come from the same config.

Usage:
    python3 tools/gen_track.py
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "server" / "src"))

from eval.track import Track  # noqa: E402

WORLD_PATH = ROOT / "client" / "worlds" / "track.wbt"

SIGN_PROTOS = {
    "stop": "StopSign",
    "speed_limit": "SpeedLimitSign",
    "caution": "CautionSign",
    "yield": "YieldSign",
}


def line_solids(track: Track) -> list[str]:
    """Solid outer boundaries plus the dashed centre line.

    Lane 0 is the rightmost lane. Both lane centres are unmarked; the two
    outer lines and the centre line are the only white markings.
    """
    total = track.length
    spacing = 0.9
    length = 1.0
    half_road = track.road_width / 2.0
    road_cfg = track.scenery.get("road", {}) if isinstance(track.scenery, dict) else {}
    if not isinstance(road_cfg, dict):
        road_cfg = {}
    center_cfg = road_cfg.get("center_line", {})
    if not isinstance(center_cfg, dict):
        center_cfg = {}
    dash = max(0.5, float(center_cfg.get("dash", 3.0)))
    gap = max(0.5, float(center_cfg.get("gap", 6.0)))
    period = dash + gap
    count = int(math.floor(total / spacing))
    out: list[str] = []

    def emit(name: str, offset: float, s: float) -> None:
        x, y, yaw, _ = track.pose(s)
        nx, ny = -math.sin(yaw), math.cos(yaw)
        out.append(
            "Solid {\n"
            f"  name \"{name}\"\n"
            f"  translation {x + offset * nx:.4f} {y + offset * ny:.4f} 0.011\n"
            f"  rotation 0 0 1 {yaw:.5f}\n"
            "  children [ Shape { appearance Appearance { material Material { "
            "diffuseColor 0.95 0.95 0.90 } } geometry Box { "
            f"size {length:.2f} {track.line_width:.2f} 0.02 }} }} ]\n"
            "}"
        )

    for side, label in ((1.0, "left"), (-1.0, "right")):
        for i in range(count):
            emit(f"lane_{label}_{i:03d}", side * half_road, i * spacing)

    for i in range(count):
        s = i * spacing
        if s % period >= dash:
            continue
        emit(f"lane_center_{i:03d}", 0.0, s)
    return out


def _pose_at(track: Track, s: float, side: str, offset: float) -> tuple[float, float, float]:
    x, y, yaw, _ = track.pose(s)
    lateral = offset if side == "left" else -offset
    nx, ny = -math.sin(yaw), math.cos(yaw)
    return x + lateral * nx, y + lateral * ny, yaw


def road_segments(track: Track) -> list[str]:
    road = track.scenery.get("road", {}) if isinstance(track.scenery, dict) else {}
    if not isinstance(road, dict):
        road = {}
    shoulder = float(road.get("shoulder_width", 0.2))
    sidewalk = float(road.get("sidewalk_width", 0.8))
    border_height = float(road.get("sidewalk_height", 0.15))
    lanes = max(1, int(road.get("number_of_lanes", track.lane_count)))
    forward_lanes = max(1, int(road.get("number_of_forward_lanes", lanes)))
    width = track.road_width + 2.0 * shoulder
    half = track.straight_length / 2.0
    radius = track.radius
    z = 0.005
    straight_common = (
        f"  width {width:.3f}\n"
        f"  numberOfLanes {lanes}\n"
        f"  numberOfForwardLanes {forward_lanes}\n"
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
        f"  numberOfForwardLanes {forward_lanes}\n"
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


def obstacle_blocks(track: Track, scenario: dict | None) -> list[str]:
    """Add scenario-only static obstacles without changing the base track."""
    if not isinstance(scenario, dict):
        return []
    obstacles = scenario.get("obstacles", [])
    if not isinstance(obstacles, list):
        return []
    out: list[str] = []
    for index, spec in enumerate(obstacles):
        if not isinstance(spec, dict):
            continue
        kind = str(spec.get("type", "")).strip().lower()
        s = float(spec.get("s", 0.0))
        lane = int(spec.get("lane", track.start_lane))
        x, y, yaw, _ = track.lane_pose(s, lane)
        name = str(spec.get("name", f"obstacle_{kind}_{index:02d}"))
        if kind == "cone":
            scale = float(spec.get("scale", 1.0))
            out.append(
                "TrafficCone {\n"
                f"  translation {x:.4f} {y:.4f} 0.005\n"
                f"  rotation 0 0 1 {yaw:.5f}\n"
                f"  name \"{name}\"\n"
                f"  scale {scale:.3f}\n"
                "}"
            )
        elif kind == "car":
            # The Car PROTO provides wheels/kinematics; a blue body makes the
            # E3.1 colour detector observable without using Camera.recognition.
            out.append(
                "Car {\n"
                f"  translation {x:.4f} {y:.4f} 0.4\n"
                f"  rotation 0 0 1 {yaw:.5f}\n"
                f"  name \"{name}\"\n"
                "  model \"static obstacle car\"\n"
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
                "  recognitionColors [ 0.06 0.25 0.85 ]\n"
                "  extensionSlot [\n"
                "    Pose {\n"
                "      translation 1.35 0 -0.05\n"
                "      children [ Shape { appearance PBRAppearance { "
                "baseColor 0.06 0.25 0.85 roughness 0.45 metalness 0 } "
                "geometry Box { size 3.6 1.65 0.70 } } ]\n"
                "    }\n"
                "  ]\n"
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


def actor_blocks(track: Track, scenario: dict | None) -> list[str]:
    """Add scenario actors whose poses are driven by a small controller.

    E3.3.0 uses one lead car. The controller follows the same parametric track
    as the generated world and is intentionally scenario-only: the ego still
    sees it through the camera and never reads its simulation pose.
    """
    if not isinstance(scenario, dict):
        return []
    actors = scenario.get("actors", [])
    if not isinstance(actors, list):
        return []
    out: list[str] = []
    for index, spec in enumerate(actors):
        if not isinstance(spec, dict):
            continue
        kind = str(spec.get("type", "car")).strip().lower()
        if kind != "car":
            continue
        s = float(spec.get("s", 0.0))
        lane = int(spec.get("lane", track.start_lane))
        x, y, yaw, _ = track.lane_pose(s, lane)
        name = str(spec.get("name", f"actor_car_{index:02d}"))
        speed = float(spec.get("speed_mps", 4.0))
        profile = spec.get("speed_profile", "")
        if isinstance(profile, (list, tuple)):
            profile = ",".join(f"{float(item[0]):g}:{float(item[1]):g}"
                               for item in profile
                               if isinstance(item, (list, tuple))
                               and len(item) >= 2)
        profile = str(profile)
        args = " ".join(
            f'"{value}"'
            for value in (f"{s:.4f}", str(lane), f"{speed:.4f}", profile)
        )
        out.append(
            "Car {\n"
            f"  translation {x:.4f} {y:.4f} 0.4\n"
            f"  rotation 0 0 1 {yaw:.5f}\n"
            f"  name \"{name}\"\n"
            "  model \"dynamic lead car\"\n"
            "  controller \"lead_car\"\n"
            f"  controllerArgs [ {args} ]\n"
            "  synchronization FALSE\n"
            "  supervisor TRUE\n"
            "  window \"<none>\"\n"
            "  wheelbase 2.6\n"
            "  trackFront 1.55\n"
            "  trackRear 1.55\n"
            "  time0To100 8\n"
            "  maxVelocity 30\n"
            "  brakeCoefficient 700\n"
            "  recognitionColors [ 0.06 0.25 0.85 ]\n"
            "  extensionSlot [\n"
            "    Pose {\n"
            "      translation 1.35 0 -0.05\n"
            "      children [ Shape { appearance PBRAppearance { "
            "baseColor 0.06 0.25 0.85 roughness 0.45 metalness 0 } "
            "geometry Box { size 3.6 1.65 0.70 } } ]\n"
            "    }\n"
            "  ]\n"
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


def build_world(track: Track, scenario: dict | None = None) -> str:
    start_x, start_y, _ = track.start_pose()
    parts = [
        "#VRML_SIM R2025a utf8",
        "# Generated by tools/gen_track.py from track/track.json. Do not edit by hand.",
        f"# {track.name}: two {track.straight_length:.0f} m straights, "
        f"{track.radius:.0f} m radius, {track.lane_count} x "
        f"{track.lane_width:.1f} m lanes.",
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
        'EXTERNPROTO "../protos/traffic/TrafficCone.proto"',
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
        "# Lane markings: outer solid lines + dashed centre line",
        *line_solids(track),
        "",
        "# Parking area and parked vehicles",
        *parking_blocks(track),
        "",
        "# Roadside traffic signs",
        *sign_blocks(track),
        "",
        "# Scenario-only static obstacles",
        *obstacle_blocks(track, scenario),
        "",
        "# Scenario actors driven by local controllers",
        *actor_blocks(track, scenario),
        "",
        "VisionCar {",
        f"  translation {start_x:.3f} {start_y:.3f} 0.4",
        f"  rotation 0 0 1 {track.start_yaw:.5f}",
        "  controller \"autopilot\"",
        "}",
        "",
    ]
    return "\n".join(parts)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate a Webots track world")
    parser.add_argument("--scenario", type=Path, default=None,
                        help="optional scenario JSON with static obstacles")
    parser.add_argument("--out", type=Path, default=WORLD_PATH,
                        help=f"output world (default: {WORLD_PATH})")
    args = parser.parse_args()

    track = Track.load()
    scenario = None
    if args.scenario is not None:
        scenario = json.loads(args.scenario.read_text(encoding="utf-8"))
        if not isinstance(scenario, dict):
            raise SystemExit("scenario must be a JSON object")
    out = args.out if args.out.is_absolute() else (ROOT / args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(build_world(track, scenario), encoding="utf-8")
    suffix = f", scenario={args.scenario.name}" if args.scenario else ""
    print(
        f"wrote {out} ({out.stat().st_size} bytes, "
        f"lap {track.length:.2f} m{suffix})"
    )


if __name__ == "__main__":
    main()
