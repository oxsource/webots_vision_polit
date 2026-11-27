"""Export a recorded run to the neutral SR scene stream (three.js viewer input).

Reads only the offline artifacts (``control.jsonl`` + ``frames/``), never the
live server. The output is renderer-agnostic: world coordinates (Webots
X/Y ground plane, Z up), ego pose, radar points, tracked targets, the track
centreline and a small HUD payload. ``gps``/``yaw`` are the simulation's
localization (ground truth in this demo): they are a render scaffold only and
must never feed perception, planning or control.

Usage:
    python3 server/tools/sr_scene_export.py --run server/artifacts/run_...
    python3 -m http.server -d viewer_three 8000
    open http://localhost:8000/?scene=data/<run>/scene.json
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from eval.track import Track  # noqa: E402
from perception.radar import RadarFusion, RadarTarget, parse_targets  # noqa: E402

DEFAULT_OUT = ROOT / "viewer_three" / "data"
CONFIG_PATH = ROOT / "server" / "config.json"


def load_radar_config() -> dict:
    if not CONFIG_PATH.exists():
        return {}
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    radar = data.get("radar")
    return radar if isinstance(radar, dict) else {}


def load_lane_width() -> float:
    if not CONFIG_PATH.exists():
        return 4.0
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        return float((data.get("lane") or {}).get("width", 4.0))
    except (OSError, json.JSONDecodeError, TypeError, ValueError):
        return 4.0


def load_lane_reference() -> float:
    if not CONFIG_PATH.exists():
        return 7.0
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        return float((data.get("lane") or {}).get("reference_x", 7.0))
    except (OSError, json.JSONDecodeError, TypeError, ValueError):
        return 7.0


def load_sensor_meta() -> dict:
    """Sensor fields shown by the SR coverage overlays (config + proto)."""
    camera_fov = 1.2
    radar_range = 80.0
    radar_fov = 1.6  # VisionCar.proto Radar.horizontalFieldOfView
    if CONFIG_PATH.exists():
        try:
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            camera_fov = float((data.get("camera") or {}).get("fov", camera_fov))
            radar = data.get("radar") or {}
            radar_range = float(radar.get("max_range_m", radar_range))
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            pass
    return {"camera_hfov_rad": camera_fov, "radar_hfov_rad": radar_fov,
            "radar_range_m": radar_range}


def read_trace(run_dir: Path) -> list[dict]:
    path = run_dir / "control.jsonl"
    records: list[dict] = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(record, dict):
                continue
            if record.get("gps") is None or record.get("yaw") is None:
                continue
            records.append(record)
    return records


def frame_files(run_dir: Path) -> dict[int, Path]:
    frames: dict[int, Path] = {}
    frame_dir = run_dir / "frames"
    if not frame_dir.exists():
        return frames
    for path in frame_dir.glob("*.jpg"):
        try:
            frames[int(path.stem)] = path
        except ValueError:
            continue
    return frames


class Centerline:
    """Map-assisted centreline used for coarse object heading and playback."""

    def __init__(self, spacing: float = 1.0) -> None:
        track = Track.load()
        samples = track.sample(spacing)
        self.x = samples.x
        self.y = samples.y
        self.yaw = samples.yaw
        half = track.road_width / 2.0
        self.left = self._offset(half)
        self.right = self._offset(-half)
        self.shoulder_left = self._offset(half + 2.5)
        self.shoulder_right = self._offset(-(half + 2.5))

    def _offset(self, offset: float) -> list[list[float]]:
        return [[round(x - offset * math.sin(yaw), 3),
                 round(y + offset * math.cos(yaw), 3), 0.02]
                for x, y, yaw in zip(self.x, self.y, self.yaw)]

    def nearest_yaw(self, x: float, y: float) -> float:
        best = None
        best_yaw = 0.0
        for px, py, yaw in zip(self.x, self.y, self.yaw):
            d2 = (px - x) ** 2 + (py - y) ** 2
            if best is None or d2 < best:
                best = d2
                best_yaw = yaw
        return best_yaw

    def points(self) -> list[list[float]]:
        return [[round(x, 3), round(y, 3), 0.02]
                for x, y in zip(self.x, self.y)]


def box_dims(kind: str, width: float) -> tuple[float, float]:
    """(length, height) for a target box; width comes from the observation."""
    if kind == "car":
        return 4.4, 1.5
    if kind == "cone":
        return max(0.3, width), 0.7
    return max(1.0, width), 0.9


def to_world(ex: float, ey: float, yaw: float,
             forward: float, lateral: float) -> tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (ex + forward * cos_yaw - lateral * sin_yaw,
            ey + forward * sin_yaw + lateral * cos_yaw)


def export(run_dir: Path, out_dir: Path, stride: int = 1,
           spacing: float = 1.0) -> dict:
    records = read_trace(run_dir)
    if not records:
        raise SystemExit(f"no usable trace records in {run_dir}")
    frames = frame_files(run_dir)
    fusion = RadarFusion(load_radar_config())
    centerline = Centerline(spacing)
    lane_width = load_lane_width()
    lane_reference = load_lane_reference()

    out_dir.mkdir(parents=True, exist_ok=True)
    out_frames = out_dir / "frames"
    out_frames.mkdir(parents=True, exist_ok=True)

    scene_frames: list[dict] = []
    path: list[list[float]] = []
    copied: set[int] = set()
    radar_points = 0
    for index, record in enumerate(records):
        if stride > 1 and index % stride != 0:
            continue
        gps = record.get("gps") or [0.0, 0.0, 0.0]
        ex, ey = float(gps[0]), float(gps[1])
        yaw = float(record.get("yaw") or 0.0)
        seq = int(record.get("seq", index + 1))
        debug = (record.get("control") or {}).get("debug") or {}
        ego_lane = debug.get("ego_lane") or {}
        lane = {
            "valid": bool(ego_lane.get("valid", False)),
            "e": round(float(ego_lane.get("e", debug.get("e", 0.0))), 4),
            "psi": round(float(ego_lane.get("psi", debug.get("psi", 0.0))), 4),
            "kappa": round(float(debug.get("kappa", 0.0)), 5),
            "confidence": round(float(ego_lane.get(
                "confidence", debug.get("confidence", 0.0))), 3),
        }
        path.append([round(ex, 3), round(ey, 3), 0.03])

        radar = []
        for target in parse_targets(record.get("radar_raw"), fusion.max_targets):
            forward, lateral = fusion.to_ego(target)
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            radar.append({
                "x": round(wx, 3), "y": round(wy, 3), "z": 0.55,
                "rate": round(float(target.speed), 3),
                "range": round(float(target.distance), 3),
            })
        radar_points += len(radar)

        objects = []
        for item in debug.get("obstacles") or []:
            if not isinstance(item, dict):
                continue
            forward = float(item.get("forward", 0.0))
            lateral = float(item.get("lateral", 0.0))
            width = float(item.get("width", 0.0))
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            length, height = box_dims(str(item.get("kind", "")), width)
            objects.append({
                "kind": str(item.get("kind", "unknown")),
                "x": round(wx, 3), "y": round(wy, 3),
                "yaw": round(centerline.nearest_yaw(wx, wy), 4),
                "w": round(width, 3), "len": round(length, 3),
                "h": round(height, 3),
                "conf": round(float(item.get("confidence", 0.0)), 3),
            })

        tracks = []
        for item in debug.get("tracks") or []:
            if not isinstance(item, dict):
                continue
            if float(item.get("missed_s", 0.0)) > 0.5:
                continue
            forward = float(item.get("forward", 0.0))
            lateral = float(item.get("lateral", 0.0))
            width = float(item.get("width", 0.0))
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            length, height = box_dims(str(item.get("kind", "")), width)
            tracks.append({
                "id": int(item.get("id", -1)),
                "kind": str(item.get("kind", "unknown")),
                "source": str(item.get("source", "mono")),
                "x": round(wx, 3), "y": round(wy, 3),
                "yaw": round(centerline.nearest_yaw(wx, wy), 4),
                "w": round(width, 3), "len": round(length, 3),
                "h": round(height, 3),
                "rate": round(float(item.get("range_rate", 0.0)), 3),
                "sigma": item.get("sigma_rate"),
            })

        camera = None
        if seq in frames:
            name = f"{seq:06d}.jpg"
            camera = f"frames/{name}"
            if seq not in copied:
                shutil.copy2(frames[seq], out_frames / name)
                copied.add(seq)

        following = debug.get("following") or {}
        radar_debug = debug.get("radar") or {}
        control = record.get("control") or {}
        hud = {
            "mode": str(control.get("mode", "")),
            "v": round(float(record.get("client_v", 0.0)), 3),
            "target": debug.get("target"),
            "gap": following.get("gap"),
            "ttc": radar_debug.get("ttc_s"),
        }

        scene_frames.append({
            "t": round(float(record.get("sim_time", 0.0)), 3),
            "seq": seq,
            "ego": {
                "x": round(ex, 3), "y": round(ey, 3), "z": 0.4,
                "yaw": round(yaw, 5),
                "v": round(float(record.get("client_v", 0.0)), 3),
            },
            "camera": camera,
            "lane": lane,
            "radar": radar,
            "objects": objects,
            "tracks": tracks,
            "hud": hud,
        })

    scene = {
        "version": 1,
        "meta": {
            "run": run_dir.name,
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "source": "control.jsonl (offline)",
            "coordinate": ("webots-world: X/Y ground plane, Z up, "
                           "yaw about +Z from +X toward +Y"),
            "pose": "simulation localization (gps/yaw); render scaffold only",
            "truth_fed_back": False,
            "lane_width_m": lane_width,
            "lane_reference_m": lane_reference,
            "sample_stride": stride,
            "frames": len(scene_frames),
            "sensors": load_sensor_meta(),
        },
        "static": {
            "centerline": centerline.points(),
            "road_left": centerline.left,
            "road_right": centerline.right,
            "shoulder_left": centerline.shoulder_left,
            "shoulder_right": centerline.shoulder_right,
            "path": path,
        },
        "frames": scene_frames,
    }

    scene_path = out_dir / "scene.json"
    scene_path.write_text(json.dumps(scene, separators=(",", ":")),
                          encoding="utf-8")
    return {
        "scene": str(scene_path),
        "frames": len(scene_frames),
        "images": len(copied),
        "radar_points": radar_points,
        "size_mb": round(scene_path.stat().st_size / 1e6, 2),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export a run to the neutral SR scene stream")
    parser.add_argument("--run", required=True, help="server/artifacts/run_*")
    parser.add_argument("--out", type=Path, default=None,
                        help="output dir (default viewer_three/data/<run>)")
    parser.add_argument("--stride", type=int, default=1,
                        help="keep every Nth trace frame")
    parser.add_argument("--spacing", type=float, default=1.0,
                        help="centreline sample spacing [m]")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    run_dir = Path(args.run)
    if not (run_dir / "control.jsonl").exists():
        raise SystemExit(f"missing control.jsonl in {run_dir}")
    out_dir = args.out or (DEFAULT_OUT / run_dir.name)
    summary = export(run_dir, out_dir, max(1, args.stride),
                     max(0.25, args.spacing))
    print(json.dumps(summary, indent=2))
    print(f"serve: python3 -m http.server -d {ROOT / 'viewer_three'} 8000")
    print(f"open:  http://localhost:8000/?scene="
          f"{out_dir.relative_to(ROOT / 'viewer_three').as_posix()}/scene.json")


if __name__ == "__main__":
    main()
