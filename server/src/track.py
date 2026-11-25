"""Track geometry and ground-truth projection for the M1 stadium loop.

The parametric centreline and the Webots world are generated from the same
``track/track.json``; this module is the single code source of the geometry
(``tools/gen_track.py`` imports it).

The projector is for evaluation only. Its output must never feed perception,
planning or control; the server's driving path only uses the camera.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TRACK_PATH = ROOT / "track" / "track.json"


@dataclass
class Track:
    name: str
    lane_width: float
    line_width: float
    straight_length: float
    radius: float
    start_x: float
    start_y: float
    start_yaw: float
    ground_x: float = 120.0
    ground_y: float = 60.0
    scenery: dict = field(default_factory=dict)

    @classmethod
    def load(cls, path: Path | str | None = None) -> "Track":
        data = json.loads(Path(path or TRACK_PATH).read_text(encoding="utf-8"))
        start = data.get("start", {})
        ground = data.get("ground", {})
        scenery = data.get("scenery", {})
        return cls(
            name=data.get("name", "track"),
            lane_width=float(data.get("lane_width", 4.0)),
            line_width=float(data.get("line_width", 0.18)),
            straight_length=float(data.get("straight_length", 70.0)),
            radius=float(data.get("radius", 15.0)),
            start_x=float(start.get("x", 0.0)),
            start_y=float(start.get("y", 0.0)),
            start_yaw=float(start.get("yaw", 0.0)),
            ground_x=float(ground.get("size_x", 120.0)),
            ground_y=float(ground.get("size_y", 60.0)),
            scenery=scenery if isinstance(scenery, dict) else {},
        )

    @property
    def length(self) -> float:
        return 2.0 * self.straight_length + 2.0 * math.pi * self.radius

    def pose(self, s: float) -> tuple[float, float, float, float]:
        """Centreline pose ``(x, y, yaw, kappa)`` at arc length ``s``."""
        length = self.straight_length
        radius = self.radius
        half = length / 2.0
        arc = math.pi * radius
        s = s % self.length

        if s < length:  # top straight, +X
            return -half + s, radius, 0.0, 0.0
        s -= length
        if s < arc:  # right semicircle, clockwise
            angle = math.pi / 2.0 - s / radius
            x = half + radius * math.cos(angle)
            y = radius * math.sin(angle)
            yaw = math.atan2(-math.cos(angle), math.sin(angle))
            return x, y, yaw, -1.0 / radius
        s -= arc
        if s < length:  # bottom straight, -X
            return half - s, -radius, math.pi, 0.0
        s -= length
        angle = -math.pi / 2.0 - s / radius  # left semicircle, clockwise
        x = -half + radius * math.cos(angle)
        y = radius * math.sin(angle)
        yaw = math.atan2(-math.cos(angle), math.sin(angle))
        return x, y, yaw, -1.0 / radius

    def sample(self, spacing: float = 0.25) -> "TrackSamples":
        count = max(8, int(round(self.length / spacing)))
        ds = self.length / count
        s = [i * ds for i in range(count)]
        xs, ys, yaws = [], [], []
        for si in s:
            x, y, yaw, _ = self.pose(si)
            xs.append(x)
            ys.append(y)
            yaws.append(yaw)
        return TrackSamples(
            s=s, x=xs, y=ys, yaw=yaws, ds=ds,
            closed=True, start=(self.start_x, self.start_y),
        )


@dataclass
class TrackSamples:
    s: list[float]
    x: list[float]
    y: list[float]
    yaw: list[float]
    ds: float
    closed: bool
    start: tuple[float, float]

    def locate(self, x: float, y: float) -> dict:
        best = None
        count = len(self.s)
        for i in range(count):
            j = (i + 1) % count
            ax, ay = self.x[i], self.y[i]
            bx, by = self.x[j], self.y[j]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            if seg2 <= 1e-12:
                continue
            t = ((x - ax) * dx + (y - ay) * dy) / seg2
            t = min(1.0, max(0.0, t))
            px, py = ax + t * dx, ay + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if best is None or d2 < best[0]:
                best = (d2, i, t, px, py, dx, dy)
        if best is None:
            return {"e": 0.0, "s": 0.0, "distance": 0.0}
        _, i, t, px, py, dx, dy = best
        norm = math.hypot(dx, dy)
        lat = (-(x - px) * dy + (y - py) * dx) / norm  # +left of travel
        s = self.s[i] + t * norm
        return {"e": lat, "s": s, "distance": math.hypot(x - px, y - py)}


class TrackEvaluator:
    """Unwrap progress and count laps from ground-truth positions."""

    def __init__(self, track: Track, spacing: float = 0.25,
                 off_lane_threshold: float | None = None) -> None:
        self.track = track
        self.samples = track.sample(spacing)
        start = self.samples.locate(track.start_x, track.start_y)
        self.start_s = start["s"]
        self.off_lane_threshold = (
            track.lane_width / 2.0 - 0.95
            if off_lane_threshold is None else off_lane_threshold
        )
        self._last_s = self.start_s
        self._distance = 0.0
        self._max_abs_e = 0.0
        self._sum_abs_e = 0.0
        self._count = 0
        self._off_lane = 0

    def update(self, x: float, y: float) -> dict:
        fix = self.samples.locate(x, y)
        delta = fix["s"] - self._last_s
        half = self.track.length / 2.0
        while delta > half:
            delta -= self.track.length
        while delta < -half:
            delta += self.track.length
        self._last_s = fix["s"]
        self._distance += delta

        e = fix["e"]
        abs_e = abs(e)
        self._max_abs_e = max(self._max_abs_e, abs_e)
        self._sum_abs_e += abs_e
        self._count += 1
        if abs_e > self.off_lane_threshold:
            self._off_lane += 1
        laps = max(0.0, self._distance) / self.track.length
        return {
            "e": e,
            "s": fix["s"],
            "distance": self._distance,
            "laps": laps,
            "off_lane": abs_e > self.off_lane_threshold,
        }

    def summary(self) -> dict:
        mean = self._sum_abs_e / self._count if self._count else None
        return {
            "track": self.track.name,
            "lap_length_m": round(self.track.length, 2),
            "laps": round(max(0.0, self._distance) / self.track.length, 3),
            "distance_m": round(self._distance, 2),
            "cross_track_abs_mean": round(mean, 4) if mean is not None else None,
            "cross_track_abs_max": round(self._max_abs_e, 4) if self._count else None,
            "off_lane_frames": self._off_lane,
            "off_lane_threshold": round(self.off_lane_threshold, 3),
        }
