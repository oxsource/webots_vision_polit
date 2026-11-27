"""Lightweight frame-to-frame tracking for dynamic obstacles.

E3.3.0 only needs a stable lead-vehicle range and range rate from the same
monocular obstacle detections used by E3.1/E3.2. This module deliberately
does not claim multi-object MOT: detections are associated by kind and a
small forward/lateral gate, the output range is a short median, and the
range rate is a least-squares slope over a short window. The tracker is
perception-only; the follow policy and the pipeline remain responsible for
speed and stop decisions.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from perception.obstacles import ObstacleObservation
from common.safety import clamp


@dataclass
class TrackedObstacle:
    track_id: int
    kind: str
    forward: float
    lateral: float
    width: float
    confidence: float
    range_rate: float = 0.0       # m/s, + opening, - closing
    source: str = "mono"          # mono | radar | fusion
    sigma_range: float | None = None
    sigma_rate: float | None = None
    age_s: float = 0.0
    missed_s: float = 0.0
    last_seen: float = 0.0
    hits: int = 1
    history: list[tuple[float, float]] = field(default_factory=list, repr=False)

    def to_dict(self) -> dict:
        return {
            "id": self.track_id,
            "kind": self.kind,
            "forward": round(self.forward, 3),
            "lateral": round(self.lateral, 3),
            "width": round(self.width, 3),
            "confidence": round(self.confidence, 3),
            "range_rate": round(self.range_rate, 3),
            "source": self.source,
            "sigma_range": (round(self.sigma_range, 3)
                            if self.sigma_range is not None else None),
            "sigma_rate": (round(self.sigma_rate, 3)
                           if self.sigma_rate is not None else None),
            "age_s": round(self.age_s, 3),
            "missed_s": round(self.missed_s, 3),
            "hits": self.hits,
        }


class ObstacleTracker:
    """Associate colour detections, median-filter range, estimate range rate."""

    def __init__(self, config: dict | None = None) -> None:
        cfg = config or {}
        self.gate_forward = float(cfg.get("track_gate_forward_m", 4.0))
        self.gate_lateral = float(cfg.get("track_gate_lateral_m", 1.5))
        self.max_missed = float(cfg.get("track_max_missed_s", 0.5))
        self.rate_window = float(cfg.get("track_rate_window_s", 0.8))
        self.min_rate_samples = max(
            3, int(cfg.get("track_min_rate_samples", 4)))
        self.max_range_rate = float(
            cfg.get("max_range_rate_mps", 8.0))
        self._next_id = 1
        self._last_time: float | None = None
        self.tracks: list[TrackedObstacle] = []

    def reset(self) -> None:
        self._next_id = 1
        self._last_time = None
        self.tracks = []

    @staticmethod
    def _score(track: TrackedObstacle, obs: ObstacleObservation) -> float:
        return (abs(obs.forward - track.forward)
                + 0.5 * abs(obs.lateral - track.lateral))

    def update(self, observations: list[ObstacleObservation],
               ego_speed: float = 0.0,
               sim_time: float | None = None) -> list[TrackedObstacle]:
        now = float(sim_time) if sim_time is not None else 0.0
        if self._last_time is None:
            dt = 0.05
        else:
            dt = clamp(now - self._last_time, 1e-3, 0.5)
        self._last_time = now

        matched: set[int] = set()
        detections = sorted(observations, key=lambda item: item.forward)
        for obs in detections:
            candidates = [
                track for track in self.tracks
                if track.track_id not in matched
                and track.kind == obs.kind
                and abs(obs.forward
                        - (track.forward + track.range_rate * dt))
                <= self.gate_forward
                and abs(obs.lateral - track.lateral) <= self.gate_lateral
            ]
            best = min(candidates, key=lambda item: self._score(item, obs),
                       default=None)
            if best is not None:
                was_missed = best.missed_s > 1e-6
                if was_missed:
                    best.history.clear()
                best.history.append((now, float(obs.forward)))
                cutoff = now - self.rate_window
                while best.history and best.history[0][0] < cutoff:
                    best.history.pop(0)
                if len(best.history) >= self.min_rate_samples:
                    times = [item[0] for item in best.history]
                    ranges = [item[1] for item in best.history]
                    mean_t = sum(times) / len(times)
                    mean_r = sum(ranges) / len(ranges)
                    denom = sum((value - mean_t) ** 2 for value in times)
                    if denom > 1e-9:
                        slope = sum(
                            (time_value - mean_t) * (range_value - mean_r)
                            for time_value, range_value
                            in zip(times, ranges)) / denom
                        best.range_rate = clamp(
                            slope, -self.max_range_rate,
                            self.max_range_rate)
                else:
                    best.range_rate = 0.0
                best.kind = obs.kind
                recent = [item[1] for item in best.history[-5:]]
                best.forward = sorted(recent)[len(recent) // 2]
                best.lateral = float(obs.lateral)
                best.width = float(obs.width)
                best.confidence = float(obs.confidence)
                best.age_s += dt
                best.missed_s = 0.0
                best.last_seen = now
                best.hits += 1
                matched.add(best.track_id)
            else:
                self.tracks.append(TrackedObstacle(
                    track_id=self._next_id,
                    kind=obs.kind,
                    forward=float(obs.forward),
                    lateral=float(obs.lateral),
                    width=float(obs.width),
                    confidence=float(obs.confidence),
                    range_rate=0.0,
                    last_seen=now,
                    history=[(now, float(obs.forward))],
                ))
                matched.add(self._next_id)
                self._next_id += 1

        active: list[TrackedObstacle] = []
        for track in self.tracks:
            if track.track_id not in matched:
                track.missed_s += dt
                track.age_s += dt
                # Do not keep a stale closing speed forever: it would make a
                # lost lead look like it is still driving away from us.
                track.range_rate *= max(0.0, 1.0 - dt / max(self.max_missed, 1e-3))
            if track.missed_s <= self.max_missed:
                active.append(track)
        self.tracks = active
        active.sort(key=lambda item: item.forward)
        return active


__all__ = ["ObstacleTracker", "TrackedObstacle"]
