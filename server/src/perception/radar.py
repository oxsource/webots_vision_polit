"""Monocular + radar fusion prototype (E3.3.1 enabler).

The camera supplies class, lateral position and lane geometry; the radar
supplies range and range rate. The fusion is deliberately thin: one-to-one
association in the ego frame, radar replaces the longitudinal state, the
camera keeps the lateral state. Unmatched radar targets inside the ego lane
become radar-only tracks, which is what a cut-in looks like before the
classifier sees it.

Measured Webots R2025a conventions (see docs/radar_fusion.md):
  * distance is measured to the target bounding-box centre, not its origin;
  * the reported azimuth is positive to the right (opposite the +Y-left frame);
  * speed is the radial opening rate in m/s (positive away), like range_rate.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from perception.lanes import LaneObservation
from perception.obstacles import obstacle_in_path
from perception.tracking import TrackedObstacle
from common.safety import clamp


@dataclass
class RadarTarget:
    distance: float
    speed: float          # m/s, + opening
    azimuth: float        # rad, + right (Webots convention)
    power: float          # dBm


def parse_targets(payload: object, max_targets: int = 12) -> list[RadarTarget]:
    """Validate the ``targets`` list sent in the frame header."""
    if not isinstance(payload, dict):
        return []
    items = payload.get("targets")
    if not isinstance(items, list):
        return []
    targets: list[RadarTarget] = []
    for item in items[:max_targets]:
        if not isinstance(item, (list, tuple)) or len(item) < 3:
            continue
        try:
            distance = float(item[0])
            speed = float(item[1])
            azimuth = float(item[2])
            power = float(item[3]) if len(item) > 3 else 0.0
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(distance) and math.isfinite(speed)
                and math.isfinite(azimuth) and math.isfinite(power)):
            continue
        if distance <= 0.0:
            continue
        targets.append(RadarTarget(distance, speed, azimuth, power))
    return targets


class RadarFusion:
    """Fuse radar targets into the monocular track list."""

    def __init__(self, config: dict | None = None) -> None:
        cfg = config or {}
        self.enabled = bool(cfg.get("enabled", False))
        self.mount_x = float(cfg.get("mount_x", 3.2))
        # The radar measures the bounding-box centre; the follower expects the
        # rear-face gap from the ego rear axle. Both offsets are vehicle
        # geometry, not sensor constants: declare them in the contract.
        self.center_offset = float(cfg.get("target_center_offset_m", 1.35))
        self.overhang = float(cfg.get("target_overhang_m", 0.35))
        self.range_bias = float(cfg.get("range_bias_m", 0.08))
        self.lateral_sign = float(cfg.get("lateral_sign", -1.0))
        self.min_range = float(cfg.get("min_range_m", 2.0))
        self.max_range = float(cfg.get("max_range_m", 80.0))
        self.gate_range = float(cfg.get("gate_range_m", 3.0))
        self.gate_lateral = float(cfg.get("gate_lateral_m", 2.0))
        self.path_margin = float(cfg.get("path_margin_m", 0.25))
        self.rate_alpha = clamp(float(cfg.get("rate_alpha", 0.3)), 0.05, 1.0)
        self.coast_s = float(cfg.get("coast_s", 0.3))
        self.ttc_min_closing = float(cfg.get("ttc_min_closing_mps", 0.5))
        self.extra_width = float(cfg.get("extra_width_m", 1.8))
        self.sigma_range = float(cfg.get("sigma_range_m", 0.12))
        self.sigma_rate = float(cfg.get("sigma_rate_mps", 0.2))
        self.max_targets = int(cfg.get("max_targets", 12))
        # The camera is inside the radar FOV, so a camera "car" that the radar
        # does not confirm while the radar reports targets is a segmentation
        # ghost. Cones have no radar cross-section and are kept. With zero
        # radar targets the radar is treated as unavailable and mono is kept.
        self.confirm_mono_cars = bool(cfg.get("confirm_mono_cars", True))
        self._rate: dict[int, float] = {}
        self._extras: list[TrackedObstacle] = []
        self._next_extra = 10000
        self._last_time: float | None = None

    def reset(self) -> None:
        self._rate.clear()
        self._extras.clear()
        self._next_extra = 10000
        self._last_time = None

    def to_ego(self, target: RadarTarget) -> tuple[float, float]:
        """Rear-face gap and +Y-left lateral offset in the ego frame."""
        distance = target.distance + self.range_bias
        forward = (self.mount_x + distance * math.cos(target.azimuth)
                   - self.center_offset - self.overhang)
        lateral = self.lateral_sign * distance * math.sin(target.azimuth)
        return forward, lateral

    def _filtered_rate(self, key: int, value: float) -> float:
        previous = self._rate.get(key)
        if previous is None or not math.isfinite(previous):
            filtered = value
        else:
            filtered = self.rate_alpha * value + (1.0 - self.rate_alpha) * previous
        self._rate[key] = filtered
        return filtered

    def _ttc(self, forward: float, rate: float) -> float | None:
        closing = -rate
        if closing <= self.ttc_min_closing or forward <= 0.0:
            return None
        return round(forward / closing, 3)

    def update(self, targets: list[RadarTarget],
               tracks: list[TrackedObstacle], lane: LaneObservation,
               lane_width: float, now: float) -> tuple[list[TrackedObstacle], dict]:
        if not self.enabled:
            return tracks, {}
        dt = 0.05 if self._last_time is None else clamp(now - self._last_time,
                                                        1e-3, 0.5)
        self._last_time = now

        converted = [(target,) + self.to_ego(target) for target in targets]
        converted = [item for item in converted
                     if self.min_range <= item[1] <= self.max_range]

        pairs = []
        for track_index, track in enumerate(tracks):
            for radar_index, (_, forward, lateral) in enumerate(converted):
                delta_range = abs(forward - track.forward)
                delta_lateral = abs(lateral - track.lateral)
                if delta_range <= self.gate_range and delta_lateral <= self.gate_lateral:
                    pairs.append((delta_range + 0.5 * delta_lateral,
                                  track_index, radar_index))
        pairs.sort(key=lambda item: item[0])
        matched_track: dict[int, int] = {}
        used_radar: set[int] = set()
        for _, track_index, radar_index in pairs:
            if track_index in matched_track or radar_index in used_radar:
                continue
            matched_track[track_index] = radar_index
            used_radar.add(radar_index)

        fused: list[TrackedObstacle] = []
        for track_index, track in enumerate(tracks):
            radar_index = matched_track.get(track_index)
            if radar_index is None:
                if (self.confirm_mono_cars and converted
                        and track.kind == "car"):
                    continue
                fused.append(track)
                continue
            _, forward, _ = converted[radar_index]
            target = converted[radar_index][0]
            rate = self._filtered_rate(track.track_id, target.speed)
            fused.append(replace(
                track,
                forward=forward,
                # The camera keeps the lateral estimate: it is the better
                # lateral sensor; radar owns the longitudinal state.
                range_rate=rate,
                source="fusion",
                sigma_range=self.sigma_range,
                sigma_rate=self.sigma_rate,
                missed_s=0.0,
                last_seen=now,
                hits=track.hits + 1,
            ))

        # Radar-only tracks: targets in the ego lane that the camera did not
        # report. This is the cut-in case; keep a short coast so a single
        # missed frame does not split the object. Match against the previous
        # extras, never against this frame's new ones, or every frame would
        # create a duplicate that later coasts as a ghost.
        incoming = [converted[index] for index in range(len(converted))
                    if index not in used_radar]
        previous = list(self._extras)
        claimed: set[int] = set()
        kept: list[TrackedObstacle] = []
        for item in incoming:
            target, forward, lateral = item
            probe = TrackedObstacle(
                track_id=-1, kind="unknown", forward=forward, lateral=lateral,
                width=self.extra_width, confidence=0.5)
            if not obstacle_in_path(probe, lane, lane_width, self.path_margin):
                continue
            best = None
            best_score = None
            for extra in previous:
                if extra.track_id in claimed:
                    continue
                delta_range = abs(extra.forward - forward)
                delta_lateral = abs(extra.lateral - lateral)
                if (delta_range <= self.gate_range
                        and delta_lateral <= self.gate_lateral):
                    score = delta_range + 0.5 * delta_lateral
                    if best_score is None or score < best_score:
                        best, best_score = extra, score
            if best is not None:
                best.forward = forward
                best.lateral = lateral
                best.range_rate = self._filtered_rate(best.track_id, target.speed)
                best.missed_s = 0.0
                best.last_seen = now
                best.hits += 1
                claimed.add(best.track_id)
                kept.append(best)
                continue
            # Do not add a radar-only duplicate next to a fused camera track.
            if any(abs(fused_track.forward - forward) <= 1.5
                   and abs(fused_track.lateral - lateral) <= 1.0
                   for fused_track in fused):
                continue
            kept.append(TrackedObstacle(
                track_id=self._next_extra,
                kind="unknown",
                forward=forward,
                lateral=lateral,
                width=self.extra_width,
                confidence=0.5,
                range_rate=self._filtered_rate(self._next_extra, target.speed),
                source="radar",
                sigma_range=self.sigma_range,
                sigma_rate=self.sigma_rate,
                last_seen=now,
                hits=1,
            ))
            self._next_extra += 1

        for extra in previous:
            if extra.track_id in claimed:
                continue
            extra.missed_s += dt
            extra.age_s += dt
            if extra.missed_s <= self.coast_s:
                kept.append(extra)
        self._extras = kept

        fused.extend(self._extras)
        fused.sort(key=lambda item: item.forward)

        leader = min((item for item in fused
                      if obstacle_in_path(item, lane, lane_width,
                                          self.path_margin)),
                     key=lambda item: item.forward, default=None)
        debug = {
            "targets": len(targets),
            "matched": len(matched_track),
            "radar_only": len(self._extras),
            "ttc_s": (self._ttc(leader.forward, leader.range_rate)
                      if leader is not None else None),
            "leader_id": leader.track_id if leader is not None else None,
            "leader_source": leader.source if leader is not None else None,
        }
        return fused, debug


def apply_follow_tuning(config: dict) -> None:
    """Adapt the follower's hold band to the radar gap reference.

    The accepted E3.3.0 hold band was tuned on the monocular gap, which is
    biased low by about 1.3 m at the operating gap. The radar reports the
    geometric rear-face gap, so the same physical hold needs a wider band.
    Do not bias the radar range to the old reference: widen the latch instead.
    """
    radar_cfg = config.get("radar") or {}
    if not radar_cfg.get("enabled"):
        return
    margin = radar_cfg.get("follow_hold_gap_margin_m")
    if margin is None:
        return
    following = config.setdefault("following", {})
    following["hold_gap_margin_m"] = max(
        float(following.get("hold_gap_margin_m", 1.0)), float(margin))


__all__ = ["RadarFusion", "RadarTarget", "apply_follow_tuning", "parse_targets"]
