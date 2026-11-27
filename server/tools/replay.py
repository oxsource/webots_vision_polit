#!/usr/bin/env python3
"""Replay a recorded run through the current pipeline and compare with the trace.

The run directory must contain contiguous 20 Hz frames (captured with
``main.py --record-all --record-max N``) plus ``control.jsonl``. Replaying from
the first frame of a run reproduces the online detector/policy state, so any
numeric drift indicates a perception/control regression.

Usage:
    python3 server/tools/replay.py --run server/artifacts/run_20261124-...
    python3 server/tools/replay.py --run <dir> --tolerance 2e-3 --overlay-dir /tmp/replay
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from main import load_config  # noqa: E402
from perception.radar import apply_follow_tuning  # noqa: E402
from pipeline import Control, Pipeline, TeleopCommand  # noqa: E402

FIELDS = ("steer", "speed", "confidence")
DEBUG_FIELDS = ("e", "psi", "kappa")


def load_records(run_dir: Path) -> dict[int, dict]:
    records: dict[int, dict] = {}
    with (run_dir / "control.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            rec = json.loads(line)
            records[int(rec["seq"])] = rec
    return records


def frame_files(run_dir: Path) -> list[tuple[int, Path]]:
    frame_dir = run_dir / "frames"
    files = []
    for path in frame_dir.glob("*.jpg"):
        try:
            files.append((int(path.stem), path))
        except ValueError:
            continue
    files.sort()
    return files


def build_header(rec: dict) -> dict:
    return {
        "sim_time": rec.get("sim_time"),
        "v": rec.get("client_v", 0.0),
        "steer": rec.get("client_steer", 0.0),
        "yaw_rate": rec.get("yaw_rate", 0.0),
        "steer_measured": rec.get("steer_measured"),
        "yaw": rec.get("yaw"),
        "gps": rec.get("gps"),
        "radar": rec.get("radar_raw"),
    }


def target_speeds(records: dict[int, dict]) -> dict[int, float]:
    """Propagate the cruise target; some stop records omit it."""
    targets: dict[int, float] = {}
    last = 0.0
    for seq in sorted(records):
        debug = records[seq].get("control", {}).get("debug", {})
        # ``target`` is the post-follow/post-obstacle command; replay needs the
        # teleop cruise request, otherwise a dynamic follow hold (target=0)
        # would be replayed as a zero-speed reset.
        value = debug.get("teleop_target")
        if value is None:
            value = debug.get("target")
        if value is not None:
            last = float(value)
        targets[seq] = last
    return targets


def compare_control(actual: Control, expected: dict, tolerance: float) -> dict:
    diffs: dict[str, float] = {}
    mismatches: dict[str, int] = {}
    if actual.mode != expected.get("mode"):
        mismatches["mode"] = 1
    for field in FIELDS:
        diff = abs(float(getattr(actual, field)) - float(expected.get(field, 0.0)))
        diffs[field] = diff
        if diff > tolerance:
            mismatches[field] = 1
    actual_debug = actual.debug
    expected_debug = expected.get("debug", {})
    for field in DEBUG_FIELDS:
        if field not in expected_debug or field not in actual_debug:
            continue
        diff = abs(float(actual_debug[field]) - float(expected_debug[field]))
        diffs[field] = diff
        if diff > tolerance:
            mismatches[field] = 1
    return {"diffs": diffs, "mismatches": mismatches}


def build_pipeline(config: dict) -> Pipeline:
    return Pipeline(
        max_speed=float(config["max_speed"]),
        max_steer=float(config["max_steer"]),
        speed_limit=float(config["speed_limit"]),
        camera=config.get("camera"),
        lane=config.get("lane"),
        policy=config.get("policy"),
        safety=config.get("safety"),
        obstacle=config.get("obstacle"),
        avoidance=config.get("avoidance"),
        following=config.get("following"),
        radar=config.get("radar"),
    )


def replay_run(run_dir: Path, tolerance: float = 2e-3,
               overlay_dir: Path | None = None,
               write_report: bool = True,
               avoid: bool = False,
               follow: bool = False,
               radar: bool = False) -> dict:
    records = load_records(run_dir)
    frames = [(seq, path) for seq, path in frame_files(run_dir) if seq in records]
    if not frames:
        raise SystemExit(f"no recorded frames with trace in {run_dir}")

    targets = target_speeds(records)
    config = load_config()
    if avoid:
        config.setdefault("avoidance", {})["enabled"] = True
    if follow:
        config.setdefault("following", {})["enabled"] = True
    if radar:
        config.setdefault("radar", {})["enabled"] = True
        if not follow and not avoid:
            config.setdefault("following", {})["enabled"] = True
        apply_follow_tuning(config)
    pipeline = build_pipeline(config)
    max_abs: dict[str, float] = {}
    mismatch_counts: dict[str, int] = {}
    compared = 0
    skipped = 0
    seqs = [seq for seq, _ in frames]
    gaps = [(a, b) for a, b in zip(seqs, seqs[1:]) if b != a + 1]
    if overlay_dir is not None:
        overlay_dir.mkdir(parents=True, exist_ok=True)

    for seq, path in frames:
        rec = records[seq]
        if rec.get("control", {}).get("mode") == "manual":
            skipped += 1
            continue
        frame = cv2.imread(str(path))
        if frame is None:
            skipped += 1
            continue
        control = pipeline.step(
            frame,
            build_header(rec),
            TeleopCommand(speed=targets[seq], mode="auto"),
        )
        result = compare_control(control, rec["control"], tolerance)
        compared += 1
        for field, diff in result["diffs"].items():
            max_abs[field] = max(max_abs.get(field, 0.0), float(diff))
        for field in result["mismatches"]:
            mismatch_counts[field] = mismatch_counts.get(field, 0) + 1
        if overlay_dir is not None and control.vis is not None:
            cv2.imwrite(str(overlay_dir / f"{seq:06d}.jpg"), control.vis)

    passed = compared > 0 and not mismatch_counts
    report = {
        "run": str(run_dir),
        "frames_compared": compared,
        "frames_skipped": skipped,
        "seq_start": seqs[0],
        "seq_end": seqs[-1],
        "contiguous": not gaps,
        "gaps": gaps[:10],
        "tolerance": tolerance,
        "max_abs": {key: round(value, 6) for key, value in max_abs.items()},
        "mismatch_frames": mismatch_counts,
        "passed": passed,
    }
    if write_report:
        (run_dir / "replay_report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return report


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay a recorded autopilot run")
    parser.add_argument("--run", required=True, help="artifacts/run_* directory")
    parser.add_argument("--tolerance", type=float, default=2e-3,
                        help="max abs numeric difference")
    parser.add_argument("--overlay-dir", type=Path, default=None,
                        help="write replay BEV overlays here")
    parser.add_argument("--avoid", action="store_true",
                        help="enable E3.2 empty-scene lane-change avoidance")
    parser.add_argument("--follow", action="store_true",
                        help="enable E3.3.0 dynamic lead-vehicle following")
    parser.add_argument("--radar", action="store_true",
                        help="enable radar+camera fusion (implies --follow)")
    args = parser.parse_args()
    if args.avoid and args.follow:
        parser.error("--avoid and --follow are mutually exclusive")
    return args


def main() -> None:
    args = parse_args()
    report = replay_run(Path(args.run), args.tolerance, args.overlay_dir,
                        avoid=args.avoid, follow=args.follow,
                        radar=args.radar)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["contiguous"]:
        print("[replay] warning: frame sequence has gaps; golden replay may drift")
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
