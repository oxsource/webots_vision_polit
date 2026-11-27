#!/usr/bin/env python3
"""Offline perception audit for recorded runs.

Reuses the recorded trace (control.jsonl) and the scenario actor script to
compare what the monocular obstacle stage measured with scenario truth. Truth
is used only here, for evaluation; the online pipeline never sees it.

The script is deliberately dependency-free (stdlib only) so it can run on any
recorded run directory:

    python3 server/tools/perception_audit.py \
        --run server/artifacts/run_20261125-174448 \
        --out reports/perception/e33_follow_5mps

Outputs:
    per_frame.csv   one row per recorded frame
    summary.json    aggregate statistics used by docs/perception_audit.md
    figure.svg      error-vs-range scatter and range sensitivity

The lead actor is reconstructed from its scenario speed profile, which the
``lead_car`` controller applies at simulation time. Ego position comes from the
logged GPS fix. Both are evaluated at the logged frame timestamp.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics as stats
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from perception.lanes import CameraModel  # noqa: E402
from eval.track import Track  # noqa: E402

FRAME_W = 640
FRAME_H = 480
# VisionCar body box spans x = -0.35 .. 3.05 from the rear-axle origin, so the
# rear face sits 0.35 m behind the lead's rear axle. The audit reports error
# against both the axle distance and the rear-face distance.
DEFAULT_REAR_OVERHANG = 0.35


# --------------------------------------------------------------------------
# scenario / truth
# --------------------------------------------------------------------------

def parse_profile(text: str) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        try:
            time_text, speed_text = item.split(":", 1)
            points.append((float(time_text), float(speed_text)))
        except ValueError:
            continue
    points.sort(key=lambda point: point[0])
    return points


def lead_arc(points: list[tuple[float, float]], fallback: float,
             start_s: float, length: float, now: float) -> float:
    """Exact integral of the piecewise-linear speed profile."""
    if not points:
        return (start_s + fallback * max(0.0, now)) % length
    s = 0.0
    for (t0, v0), (t1, v1) in zip(points, points[1:]):
        if now <= t0:
            break
        end = min(now, t1)
        if end > t0:
            slope = (v1 - v0) / max(t1 - t0, 1e-6)
            span = end - t0
            s += v0 * span + 0.5 * slope * span * span
        if now <= t1:
            break
    else:
        if now > points[-1][0]:
            s += points[-1][1] * (now - points[-1][0])
    return (start_s + s) % length


def load_actor(scenario_path: Path) -> dict:
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    actors = scenario.get("actors") or []
    if not actors:
        raise SystemExit(f"scenario has no actors: {scenario_path}")
    actor = actors[0]
    return {
        "name": actor.get("name", "lead"),
        "s0": float(actor.get("s", 0.0)),
        "lane": int(actor.get("lane", 0)),
        "speed": float(actor.get("speed_mps", 0.0)),
        "profile": parse_profile(str(actor.get("speed_profile", ""))),
        "scenario": scenario.get("name", scenario_path.stem),
    }


# --------------------------------------------------------------------------
# trace access
# --------------------------------------------------------------------------

def load_records(run_dir: Path) -> dict[int, dict]:
    records: dict[int, dict] = {}
    with (run_dir / "control.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            record = json.loads(line)
            records[int(record["seq"])] = record
    return records


def recorded_seqs(run_dir: Path) -> list[int]:
    frame_dir = run_dir / "frames"
    seqs = []
    for path in frame_dir.glob("*.jpg"):
        try:
            seqs.append(int(path.stem))
        except ValueError:
            continue
    return sorted(seqs)


# --------------------------------------------------------------------------
# statistics helpers
# --------------------------------------------------------------------------

def describe(values: list[float]) -> dict:
    if not values:
        return {"n": 0}
    ordered = sorted(values)
    count = len(values)
    abs_values = sorted(abs(value) for value in values)
    return {
        "n": count,
        "bias": round(stats.mean(values), 3),
        "mae": round(stats.mean(abs(value) for value in values), 3),
        "rmse": round(math.sqrt(stats.mean(value * value
                                           for value in values)), 3),
        "p95_abs": round(abs_values[min(count - 1, int(0.95 * count))], 3),
        "max_abs": round(abs_values[-1], 3),
        "std": round(stats.pstdev(values), 3) if count > 1 else 0.0,
    }


def bin_label(value: float, width: float = 2.0) -> str:
    low = math.floor(value / width) * width
    return f"{low:.0f}-{low + width:.0f}"


def error_by_range(rows: list[dict], error_key: str) -> dict:
    bins: dict[str, list[float]] = {}
    for row in rows:
        value = row.get(error_key)
        if value is None:
            continue
        bins.setdefault(bin_label(row["true_face_m"]), []).append(value)
    return {label: describe(values) for label, values in sorted(bins.items())}


# --------------------------------------------------------------------------
# sensitivity of the ground-row unprojection
# --------------------------------------------------------------------------

def sensitivity_table(camera: CameraModel) -> list[dict]:
    rows = []
    for forward in (10, 12, 16, 20, 24, 30, 40, 50):
        row = camera.project(forward, 0.0, 0.0)[1]
        if not math.isfinite(row):
            continue
        u = (FRAME_W - 1) / 2.0
        plus = camera.unproject(u, row + 0.5)[0]
        minus = camera.unproject(u, row - 0.5)[0]
        per_px = abs(plus - minus)
        # One pixel is fy * dtheta; 0.1 deg = 1.745e-3 rad.
        pitch_01deg = per_px * camera.fy * math.radians(0.1)
        height = camera.unproject(u, row)[0]
        # 1 cm mount-height error at the same row.
        upper = CameraModel(width=camera.width, height=camera.height,
                            fov=camera.fov, pitch=camera.pitch,
                            mount_x=camera.mount_x,
                            mount_z=camera.mount_z + 0.01)
        height_1cm = abs(upper.unproject(u, row)[0] - height)
        rows.append({
            "forward_m": forward,
            "row_px": round(row, 1),
            "m_per_px": round(per_px, 3),
            "m_per_0.1deg_pitch": round(pitch_01deg, 3),
            "m_per_1cm_mount_z": round(height_1cm, 3),
        })
    return rows


# --------------------------------------------------------------------------
# main audit
# --------------------------------------------------------------------------

def audit(run_dir: Path, scenario_path: Path, limit: int | None,
          rear_overhang: float) -> tuple[list[dict], dict]:
    actor = load_actor(scenario_path)
    track = Track.load()
    records = load_records(run_dir)
    seqs = recorded_seqs(run_dir)
    if limit:
        seqs = seqs[:limit]
    server_config = json.loads((ROOT / "server" / "config.json").read_text())
    camera = CameraModel.from_config(server_config.get("camera"))
    radar_cfg = server_config.get("radar") or {}
    radar_mount = float(radar_cfg.get("mount_x", 3.2))
    radar_center = float(radar_cfg.get("target_center_offset_m", 1.35))
    radar_overhang = float(radar_cfg.get("target_overhang_m", 0.35))
    radar_bias = float(radar_cfg.get("range_bias_m", 0.08))

    rows: list[dict] = []
    for seq in seqs:
        record = records.get(seq)
        if record is None:
            continue
        now = float(record["sim_time"])
        gps = record.get("gps") or [0.0, 0.0, 0.0]
        ego_x, ego_y = float(gps[0]), float(gps[1])
        # The client sends the GPS position as [x, y, z]; the heading comes from
        # the inertial unit in the separate ``yaw`` field.
        ego_yaw = float(record.get("yaw") or 0.0)
        lead_s = lead_arc(actor["profile"], actor["speed"], actor["s0"],
                          track.length, now)
        lead_x, lead_y, lead_yaw, _ = track.lane_pose(lead_s, actor["lane"])
        true_range = math.hypot(lead_x - ego_x, lead_y - ego_y)
        # The detectors and the follower consume the target's rear-face x in
        # the ego frame, not the Euclidean line of sight. On the 15 m-radius
        # curves the two differ by metres, so truth must be the same quantity.
        face_x = lead_x - rear_overhang * math.cos(lead_yaw)
        face_y = lead_y - rear_overhang * math.sin(lead_yaw)
        fdx, fdy = face_x - ego_x, face_y - ego_y
        true_face = fdx * math.cos(ego_yaw) + fdy * math.sin(ego_yaw)

        # Lead bearing in the ego frame, using the same camera model the
        # detector uses. This separates "segmentation dropped it" from "the
        # lead is outside the field of view" (the 15 m-radius curves).
        dx, dy = lead_x - ego_x, lead_y - ego_y
        ego_forward = dx * math.cos(ego_yaw) + dy * math.sin(ego_yaw)
        ego_lateral = -dx * math.sin(ego_yaw) + dy * math.cos(ego_yaw)
        proj_u, proj_v = camera.project(ego_forward, ego_lateral, 0.0)
        out_of_fov = (not (math.isfinite(proj_u) and math.isfinite(proj_v))
                      or proj_u < 0.0 or proj_u > FRAME_W - 1
                      or proj_v < 0.0 or proj_v > FRAME_H - 1)

        ego_s = float((record.get("gt") or {}).get("s", math.nan))
        along_gap = (lead_s - ego_s) % track.length
        if along_gap > track.length / 2.0:
            along_gap -= track.length

        debug = (record.get("control") or {}).get("debug") or {}
        obstacles = [item for item in (debug.get("obstacles") or [])
                     if item.get("kind") == "car"]
        detection = None
        if obstacles:
            detection = min(obstacles,
                            key=lambda item: abs(item["forward"] - true_face))
        tracks = debug.get("tracks") or []
        selection = debug.get("following") or {}
        selected = next((item for item in tracks
                         if item.get("id") == selection.get("track_id")), None)
        nearest = min(tracks,
                      key=lambda item: abs(item["forward"] - true_face),
                      default=None)

        # Raw radar targets, converted with the production constants, and the
        # best fused/radar track. The audit measures the sensor and the fused
        # output separately so a fusion regression is visible.
        radar_targets = []
        raw_radar = record.get("radar_raw") or {}
        raw_items = raw_radar.get("targets") if isinstance(raw_radar, dict) else None
        if isinstance(raw_items, list):
            for item in raw_items:
                if not isinstance(item, (list, tuple)) or len(item) < 3:
                    continue
                try:
                    distance = float(item[0])
                    speed = float(item[1])
                    azimuth = float(item[2])
                except (TypeError, ValueError):
                    continue
                if not (math.isfinite(distance) and math.isfinite(speed)
                        and math.isfinite(azimuth)) or distance <= 0.0:
                    continue
                forward = (radar_mount + (distance + radar_bias)
                           * math.cos(azimuth) - radar_center - radar_overhang)
                radar_targets.append((forward, speed, azimuth, distance))
        radar_best = min(radar_targets,
                         key=lambda item: abs(item[0] - true_face),
                         default=None)
        fused_candidates = [item for item in tracks
                            if item.get("source") in ("fusion", "radar")]
        fused_best = min(fused_candidates,
                         key=lambda item: abs(item["forward"] - true_face),
                         default=None)

        box = detection.get("bbox") if detection else None
        row = (int(box[1]) + int(box[3]) - 1) if box else None
        rows.append({
            "seq": seq,
            "sim_time": now,
            "ego_s": ego_s,
            "ego_v": float(record.get("client_v", 0.0)),
            "lead_s": lead_s,
            "true_range_m": true_range,
            "true_face_m": true_face,
            "along_path_gap_m": along_gap,
            "truth_fwd_m": ego_forward,
            "truth_lat_m": ego_lateral,
            "truth_u": proj_u,
            "truth_v": proj_v,
            "truth_out_of_fov": out_of_fov,
            "det_forward_m": detection["forward"] if detection else None,
            "det_error_m": (detection["forward"] - true_face)
            if detection else None,
            "det_lateral_m": detection["lateral"] if detection else None,
            "det_conf": detection["confidence"] if detection else None,
            "bbox_x": int(box[0]) if box else None,
            "bbox_y": int(box[1]) if box else None,
            "bbox_w": int(box[2]) if box else None,
            "bbox_h": int(box[3]) if box else None,
            "bbox_row": row,
            "bbox_clipped_x": (box is not None
                               and (box[0] <= 0 or box[0] + box[2] >= FRAME_W - 1)),
            "bbox_clipped_bottom": (box is not None
                                    and box[1] + box[3] >= FRAME_H - 1),
            "n_detections": len(obstacles),
            "n_tracks": len(tracks),
            "nearest_track_id": nearest["id"] if nearest else None,
            "n_ghost_tracks": sum(
                1 for item in tracks
                if abs(item["forward"] - true_face) > 3.0),
            "sel_track_id": selected["id"] if selected else None,
            "sel_forward_m": selected["forward"] if selected else None,
            "sel_range_rate": selected["range_rate"] if selected else None,
            "sel_missed_s": selected["missed_s"] if selected else None,
            "gap_cmd_m": selection.get("gap"),
            "state": selection.get("state"),
            "radar_targets": len(radar_targets),
            "radar_distance_m": radar_best[3] if radar_best else None,
            "radar_forward_m": radar_best[0] if radar_best else None,
            "radar_error_m": ((radar_best[0] - true_face)
                              if radar_best else None),
            "radar_rate": radar_best[1] if radar_best else None,
            "fused_forward_m": fused_best["forward"] if fused_best else None,
            "fused_error_m": ((fused_best["forward"] - true_face)
                              if fused_best else None),
            "fused_rate": (fused_best["range_rate"] if fused_best else None),
            "fused_source": (fused_best.get("source") if fused_best else None),
            "leader_source": (selected.get("source") if selected else None),
        })

    # Truth range rate from a 0.2 s central difference over the reconstructed
    # lead/ego range. Positive = opening.
    for index, row in enumerate(rows):
        first = rows[max(0, index - 2)]
        last = rows[min(len(rows) - 1, index + 2)]
        span = last["sim_time"] - first["sim_time"]
        # Positive = opening, the same convention as the tracker and the radar.
        row["true_range_rate"] = (
            (last["true_face_m"] - first["true_face_m"]) / span
            if span > 1e-6 else 0.0)

    # Raw per-frame range derivative of the matched detection, independent of
    # the tracker. This isolates the sensor observable from association.
    for index, row in enumerate(rows):
        first = rows[max(0, index - 2)]
        last = rows[min(len(rows) - 1, index + 2)]
        span = last["sim_time"] - first["sim_time"]
        raw_first = first["det_forward_m"]
        raw_last = last["det_forward_m"]
        if span > 1e-6 and raw_first is not None and raw_last is not None:
            row["raw_range_rate"] = (raw_first - raw_last) / span
        else:
            row["raw_range_rate"] = None

    for row in rows:
        for rate_key, error_key, truth_key in (
                ("radar_rate", "radar_rate_error", "true_range_rate"),
                ("fused_rate", "fused_rate_error", "true_range_rate")):
            value = row[rate_key]
            row[error_key] = (value - row[truth_key]
                              if value is not None else None)

    for row in rows:
        rate = row["sel_range_rate"]
        true_rate = row["true_range_rate"]
        closing_true = -true_rate
        closing_est = -rate if rate is not None else None
        row["ttc_true_s"] = (row["true_face_m"] / closing_true
                             if closing_true > 0.5 else None)
        row["ttc_est_s"] = (row["sel_forward_m"] / closing_est
                            if closing_est is not None and closing_est > 0.5
                            and row["sel_forward_m"] > 0 else None)

    summary = build_summary(run_dir, scenario_path, actor, rows, camera)
    return rows, summary


def build_summary(run_dir: Path, scenario_path: Path, actor: dict,
                  rows: list[dict], camera: CameraModel) -> dict:
    matched = [row for row in rows if row["det_error_m"] is not None]
    ranges = [row["true_range_m"] for row in rows]

    by_bin: dict[str, dict] = {}
    for row in matched:
        by_bin.setdefault(bin_label(row["true_face_m"]), []).append(
            row["det_error_m"])
    detection_by_range = {label: describe(values)
                          for label, values in sorted(by_bin.items())}

    radar_rows = [row for row in rows
                  if row.get("radar_forward_m") is not None]
    fused_rows = [row for row in rows
                  if row.get("fused_forward_m") is not None]
    radar_closing = [row for row in radar_rows
                     if row.get("radar_rate_error") is not None
                     and row["true_range_rate"] < -0.3]
    fused_closing = [row for row in fused_rows
                     if row.get("fused_rate_error") is not None
                     and row["true_range_rate"] < -0.3]
    fused_sources: dict[str, int] = {}
    leader_sources: dict[str, int] = {}
    for row in rows:
        for key, bucket in (("fused_source", fused_sources),
                            ("leader_source", leader_sources)):
            value = row.get(key)
            if value:
                bucket[value] = bucket.get(value, 0) + 1
    ttc_fused = []
    for row in fused_rows:
        rate = row.get("fused_rate")
        if (rate is None or rate >= -0.5
                or row["true_range_rate"] >= -0.3
                or row["fused_forward_m"] <= 0.0):
            continue
        truth = row["true_face_m"] / (-row["true_range_rate"])
        if truth > 10.0:
            continue
        ttc_fused.append((truth, row["fused_forward_m"] / (-rate)))
    ttc_fused_errors = [estimate - truth for truth, estimate in ttc_fused]
    ttc_bands: dict[str, list[float]] = {"1-2": [], "2-4": [], "4-10": []}
    for truth, estimate in ttc_fused:
        label = "1-2" if truth < 2.0 else ("2-4" if truth < 4.0 else "4-10")
        ttc_bands[label].append(estimate - truth)
    radar_summary = {
        "available": bool(radar_rows or fused_rows),
        "frames_with_targets": len(radar_rows),
        "coverage_fraction": round(len(radar_rows) / max(1, len(rows)), 3),
        "range": describe([row["radar_error_m"] for row in radar_rows]),
        "range_by_true_range": error_by_range(radar_rows, "radar_error_m"),
        "raw_rate_closing": describe(
            [row["radar_rate_error"] for row in radar_closing]),
        "raw_rate_sign_flip": round(
            sum(1 for row in radar_closing if row["radar_rate"] > 0.3)
            / max(1, len(radar_closing)), 3),
        "fused_frames": len(fused_rows),
        "fused_coverage_fraction": round(
            len(fused_rows) / max(1, len(rows)), 3),
        "fused_range": describe(
            [row["fused_error_m"] for row in fused_rows]),
        "fused_range_by_true_range": error_by_range(
            fused_rows, "fused_error_m"),
        "fused_rate_closing": describe(
            [row["fused_rate_error"] for row in fused_closing]),
        "fused_rate_sign_flip": round(
            sum(1 for row in fused_closing if row["fused_rate"] > 0.3)
            / max(1, len(fused_closing)), 3),
        "fused_ttc_error": describe(ttc_fused_errors),
        "fused_ttc_by_band": {label: describe(values)
                              for label, values in ttc_bands.items()},
        "fused_sources": fused_sources,
        "leader_sources": leader_sources,
    }

    consumed = [row["gap_cmd_m"] - row["true_face_m"] for row in rows
                if row["gap_cmd_m"] is not None]
    consumed_along = [row["gap_cmd_m"] - row["along_path_gap_m"]
                      for row in rows if row["gap_cmd_m"] is not None]
    hold = [row["det_error_m"] for row in matched if row["state"] == "hold"]
    unmatched = [row for row in rows if row["det_error_m"] is None]

    closing = [row for row in rows
               if row["true_range_rate"] < -0.3
               and row["sel_range_rate"] is not None]
    opening = [row for row in rows
               if row["true_range_rate"] > 0.3
               and row["sel_range_rate"] is not None]
    rate_errors = [row["sel_range_rate"] - row["true_range_rate"]
                   for row in closing]
    sign_wrong = sum(1 for row in closing
                     if abs(row["sel_range_rate"]) > 0.3
                     and (row["sel_range_rate"] > 0)
                     != (row["true_range_rate"] > 0))

    def classify(items: list[dict]) -> dict:
        counts = {"closing": 0, "static": 0, "opening": 0}
        for row in items:
            value = row["sel_range_rate"]
            if value < -0.3:
                counts["closing"] += 1
            elif value > 0.3:
                counts["opening"] += 1
            else:
                counts["static"] += 1
        total = max(1, len(items))
        return {key: round(value / total, 3)
                for key, value in counts.items()}

    raw_closing = [row["raw_range_rate"] - row["true_range_rate"]
                   for row in closing
                   if row.get("raw_range_rate") is not None]

    ttc_pairs = [(row["ttc_true_s"], row["ttc_est_s"]) for row in rows
                 if row["ttc_true_s"] is not None
                 and row["ttc_est_s"] is not None
                 and row["ttc_true_s"] <= 10.0]
    ttc_errors = [estimate - truth for truth, estimate in ttc_pairs]

    states: dict[str, int] = {}
    for row in rows:
        states[row["state"] or "none"] = states.get(row["state"] or "none", 0) + 1

    nearest_ids = [row["nearest_track_id"] for row in rows
                   if row["nearest_track_id"] is not None]
    id_changes = sum(1 for first, last in zip(nearest_ids, nearest_ids[1:])
                     if first != last)
    distinct_ids = len(set(nearest_ids))

    return {
        "run": str(run_dir),
        "scenario": actor["scenario"],
        "scenario_path": str(scenario_path),
        "frames": len(rows),
        "truth_range_m": {
            "min": round(min(ranges), 3),
            "median": round(stats.median(ranges), 3),
            "max": round(max(ranges), 3),
        },
        "truth_gap_m": {
            "min": round(min(row["true_face_m"] for row in rows), 3),
            "median": round(stats.median(
                [row["true_face_m"] for row in rows]), 3),
            "max": round(max(row["true_face_m"] for row in rows), 3),
        },
        "detection": {
            "matched_frames": len(matched),
            "dropped_frames": len(rows) - len(matched),
            "dropped_in_fov": sum(1 for row in unmatched
                                  if not row["truth_out_of_fov"]),
            "dropped_out_of_fov": sum(1 for row in unmatched
                                      if row["truth_out_of_fov"]),
            "all": describe([row["det_error_m"] for row in matched]),
            "by_true_range": detection_by_range,
            "hold_stability": describe(hold),
        },
        "radar": radar_summary,
        "range_definition": {
            # Only meaningful while the lead is on the same path section; a
            # stopped ego and a lead half a lap away produce nonsense.
            "forward_minus_along_path_0_45m": describe(
                [row["true_face_m"] - row["along_path_gap_m"] for row in rows
                 if 0.0 < row["along_path_gap_m"] < 45.0]),
        },
        "consumed_gap": describe(consumed),
        "consumed_gap_vs_along_path": describe(consumed_along),
        "range_rate": {
            "closing_frames": len(closing),
            "opening_frames": len(opening),
            "error_on_closing": describe(rate_errors),
            "raw_derivative_error_on_closing": describe(raw_closing),
            "closing_frames_classified": classify(closing),
            "opening_frames_classified": classify(opening),
            "sign_flip_when_estimated": round(
                sign_wrong / max(1, len(closing)), 3),
            "saturated_at_8mps": sum(
                1 for row in closing
                if abs(row["sel_range_rate"]) >= 7.99),
        },
        "ttc": {
            "frames": len(ttc_pairs),
            "truth_median_s": round(stats.median([pair[0] for pair in ttc_pairs]
                                                 ), 2) if ttc_pairs else None,
            "estimated_median_s": round(stats.median(
                [pair[1] for pair in ttc_pairs]), 2) if ttc_pairs else None,
            "error": describe(ttc_errors),
        },
        "tracking": {
            "tracks_per_frame_mean": round(stats.mean(
                row["n_tracks"] for row in rows), 2),
            "tracks_per_frame_max": max(row["n_tracks"] for row in rows),
            "frames_with_extra_tracks": sum(
                1 for row in rows if row["n_tracks"] > 1),
            "frames_with_ghost": sum(
                1 for row in rows if row["n_ghost_tracks"] > 0),
            "nearest_id_changes": id_changes,
            "distinct_nearest_ids": distinct_ids,
        },
        "states": states,
        "sensitivity": sensitivity_table(camera),
        "caveats": [
            "Truth is the scripted lead actor plus the logged Webots GPS; it is "
            "used for evaluation only.",
            "The rear-face reference is 0.35 m behind the lead rear axle "
            "(VisionCar body box), so errors are quoted against the face.",
            "Frames are recorded JPEGs; the online pipeline used the same "
            "recorded frames in the golden replay.",
            "Single scenario, single 20 s window per run; range coverage is "
            "limited to the gaps the scenario actually opens.",
        ],
    }


# --------------------------------------------------------------------------
# figure
# --------------------------------------------------------------------------

def write_svg(rows: list[dict], summary: dict, path: Path) -> None:
    width, height = 1000, 420
    top, left = 50, 70
    left_w, left_h = 500, 300
    right, right_w, right_h = 660, 280, 300
    x_min, x_max = 10.0, 26.0
    y_min, y_max = -8.0, 8.0

    def sx(value: float) -> float:
        return left + (value - x_min) / (x_max - x_min) * left_w

    def sy(value: float) -> float:
        return top + left_h - (value - y_min) / (y_max - y_min) * left_h

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" '
        f'height="{height}" viewBox="0 0 {width} {height}" '
        'font-family="sans-serif" font-size="12">',
        f'<rect width="{width}" height="{height}" fill="white"/>',
        f'<text x="{left}" y="24" font-size="14">'
        'Monocular range error vs truth (recorded frames)</text>',
        f'<text x="{right}" y="24" font-size="14">'
        'Range error from 1 px of bbox row</text>',
        f'<rect x="{left}" y="{top}" width="{left_w}" height="{left_h}" '
        'fill="none" stroke="#999"/>',
        f'<rect x="{right}" y="{top}" width="{right_w}" height="{right_h}" '
        'fill="none" stroke="#999"/>',
    ]
    for value in (-8, -4, 0, 4, 8):
        y = sy(value)
        parts.append(f'<line x1="{left}" y1="{y}" x2="{left + left_w}" '
                     f'y2="{y}" stroke="#eee"/>')
        parts.append(f'<text x="{left - 8}" y="{y + 4}" '
                     f'text-anchor="end">{value}</text>')
    for value in (10, 14, 18, 22, 26):
        x = sx(value)
        parts.append(f'<line x1="{x}" y1="{top}" x2="{x}" '
                     f'y2="{top + left_h}" stroke="#eee"/>')
        parts.append(f'<text x="{x}" y="{top + left_h + 16}" '
                     f'text-anchor="middle">{value}</text>')
    parts.append(f'<text x="{left + left_w / 2}" y="{top + left_h + 36}" '
                 'text-anchor="middle">truth range [m]</text>')
    parts.append(f'<text x="18" y="{top + left_h / 2}" '
                 f'transform="rotate(-90 18 {top + left_h / 2})" '
                 'text-anchor="middle">error [m]</text>')
    for row in rows:
        if row["det_error_m"] is None:
            continue
        parts.append(
            f'<circle cx="{sx(row["true_face_m"]):.1f}" '
            f'cy="{sy(max(y_min, min(y_max, row["det_error_m"]))):.1f}" '
            'r="1.6" fill="#4a7ebb" fill-opacity="0.55"/>')
    for label, values in summary["detection"]["by_true_range"].items():
        if not values.get("n"):
            continue
        low, high = (float(part) for part in label.split("-"))
        parts.append(
            f'<rect x="{sx(low)}" y="{sy(values["bias"]) - 3}" '
            f'width="{sx(high) - sx(low)}" height="6" fill="#d24b40"/>')

    # Right panel: range sensitivity of one bbox pixel.
    sensitivity = summary["sensitivity"]
    top_rate = max(item["m_per_px"] for item in sensitivity)
    rate_min = 10
    rate_max = 52

    def rx(value: float) -> float:
        return right + (value - rate_min) / (rate_max - rate_min) * right_w

    def ry(value: float) -> float:
        return top + right_h - value / top_rate * right_h

    for value in (0.0, 1.0, 2.0, 3.0):
        y = ry(value)
        parts.append(f'<line x1="{right}" y1="{y}" x2="{right + right_w}" '
                     f'y2="{y}" stroke="#eee"/>')
        parts.append(f'<text x="{right - 8}" y="{y + 4}" '
                     f'text-anchor="end">{value:.0f} m</text>')
    for value in (10, 20, 30, 40, 50):
        x = rx(value)
        parts.append(f'<line x1="{x}" y1="{top}" x2="{x}" '
                     f'y2="{top + right_h}" stroke="#eee"/>')
        parts.append(f'<text x="{x}" y="{top + right_h + 16}" '
                     f'text-anchor="middle">{value}</text>')
    points = " ".join(f"{rx(item['forward_m']):.1f},{ry(item['m_per_px']):.1f}"
                      for item in sensitivity)
    parts.append(f'<polyline points="{points}" fill="none" '
                 'stroke="#d24b40" stroke-width="1.5"/>')
    for item in sensitivity:
        parts.append(f'<circle cx="{rx(item["forward_m"]):.1f}" '
                     f'cy="{ry(item["m_per_px"]):.1f}" r="3" '
                     'fill="#d24b40"/>')
    parts.append(f'<text x="{right + right_w / 2}" '
                 f'y="{top + right_h + 36}" text-anchor="middle">'
                 'truth range [m]</text>')
    parts.append('</svg>')
    path.write_text("\n".join(parts), encoding="utf-8")


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", required=True,
                        help="recorded run directory with control.jsonl")
    parser.add_argument("--scenario",
                        default=str(ROOT / "track" / "scenarios"
                                    / "e33_dynamic_lead.json"))
    parser.add_argument("--limit", type=int, default=None,
                        help="audit only the first N recorded frames")
    parser.add_argument("--rear-overhang", type=float,
                        default=DEFAULT_REAR_OVERHANG)
    parser.add_argument("--out", default=None,
                        help="output directory (default: reports/perception/<run>)")
    args = parser.parse_args()

    run_dir = Path(args.run).resolve()
    if not (run_dir / "control.jsonl").exists():
        raise SystemExit(f"missing control.jsonl in {run_dir}")
    if not (run_dir / "frames").is_dir():
        raise SystemExit(f"missing frames/ in {run_dir}")
    out_dir = Path(args.out) if args.out else (
        ROOT / "reports" / "perception" / run_dir.name)
    out_dir.mkdir(parents=True, exist_ok=True)

    rows, summary = audit(run_dir, Path(args.scenario), args.limit,
                          args.rear_overhang)

    columns = [
        "seq", "sim_time", "ego_s", "ego_v", "lead_s",
        "true_range_m", "true_face_m", "true_range_rate", "raw_range_rate",
        "radar_targets", "radar_distance_m", "radar_forward_m",
        "radar_error_m", "radar_rate", "radar_rate_error",
        "fused_forward_m", "fused_error_m", "fused_rate", "fused_rate_error",
        "fused_source", "leader_source",
        "along_path_gap_m", "truth_fwd_m", "truth_lat_m",
        "truth_u", "truth_v", "truth_out_of_fov",
        "det_forward_m", "det_error_m", "det_lateral_m", "det_conf",
        "bbox_x", "bbox_y", "bbox_w", "bbox_h", "bbox_row",
        "bbox_clipped_x", "bbox_clipped_bottom",
        "n_detections", "n_tracks", "nearest_track_id", "n_ghost_tracks",
        "sel_track_id", "sel_forward_m", "sel_range_rate", "sel_missed_s",
        "gap_cmd_m", "state", "ttc_true_s", "ttc_est_s",
    ]
    with (out_dir / "per_frame.csv").open("w", newline="",
                                         encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns,
                                extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: ("" if row.get(key) is None else row.get(key))
                             for key in columns})
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8")
    write_svg(rows, summary, out_dir / "figure.svg")

    print(f"audit: {run_dir.name} frames={summary['frames']} "
          f"out={out_dir}")
    print(f"  truth range {summary['truth_range_m']['min']}.."
          f"{summary['truth_range_m']['max']} m "
          f"(median {summary['truth_range_m']['median']})")
    for label, values in summary["detection"]["by_true_range"].items():
        if not values.get("n"):
            continue
        print(f"  {label:>7} m  n={values['n']:4d}  bias={values['bias']:+6.2f}"
              f"  MAE={values['mae']:5.2f}  p95={values['p95_abs']:5.2f}"
              f"  max={values['max_abs']:5.2f}")
    detection = summary["detection"]
    print(f"  detections: {detection['matched_frames']} matched, "
          f"{detection['dropped_frames']} dropped "
          f"({detection['dropped_in_fov']} in FOV, "
          f"{detection['dropped_out_of_fov']} outside FOV)")
    los = summary["range_definition"]["forward_minus_along_path_0_45m"]
    print(f"  forward (x) minus along-path gap: bias={los.get('bias')} "
          f"p95={los.get('p95_abs')} max={los.get('max_abs')}")
    rate = summary["range_rate"]
    print(f"  range_rate: closing={rate['closing_frames']} "
          f"RMSE={rate['error_on_closing'].get('rmse')} "
          f"p95={rate['error_on_closing'].get('p95_abs')} "
          f"raw_RMSE={rate['raw_derivative_error_on_closing'].get('rmse')}")
    print(f"  closing frames classified "
          f"{rate['closing_frames_classified']}")
    ttc = summary["ttc"]
    print(f"  ttc: n={ttc['frames']} truth_med={ttc['truth_median_s']} "
          f"est_med={ttc['estimated_median_s']} "
          f"err_p95={ttc['error'].get('p95_abs')}")
    radar = summary["radar"]
    if radar["available"]:
        print(f"  radar: targets={radar['frames_with_targets']} "
              f"range_bias={radar['range'].get('bias')} "
              f"MAE={radar['range'].get('mae')} "
              f"fused={radar['fused_frames']} "
              f"fused_MAE={radar['fused_range'].get('mae')} "
              f"fused_rate_RMSE={radar['fused_rate_closing'].get('rmse')} "
              f"ttc_p95={radar['fused_ttc_error'].get('p95_abs')}")
        print(f"  radar sources: fused={radar['fused_sources']} "
              f"leader={radar['leader_sources']}")
    tracking = summary["tracking"]
    print(f"  tracking: {tracking['tracks_per_frame_mean']} tracks/frame, "
          f"{tracking['frames_with_extra_tracks']} frames with extras, "
          f"{tracking['distinct_nearest_ids']} distinct lead ids")


if __name__ == "__main__":
    main()
