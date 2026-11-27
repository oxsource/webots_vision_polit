"""Classical static-obstacle detection on the front camera.

E3.1 deliberately keeps the first obstacle stage small: traffic cones and a
static car are detected by colour/shape/size cues in the image. The bottom
centre of each detection is intersected with the flat ground plane to get
vehicle-frame coordinates; no stereo or lidar is used. E3.2 adds an optional
``path_offset`` to the same gate for the adjacent-lane check and for clearing
the blocker after a lane change; the observation interface is unchanged.

The detector only returns observations. It does not decide whether to
follow, stop or steer around an object. That decision belongs to the
pipeline/behaviour layer.

The colour convention is part of the scenario, not a general-purpose vision
claim: the cone uses its orange Webots texture and the static car body is
blue. A later stage can replace this detector without changing the
``ObstacleObservation`` interface.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from perception.lanes import CameraModel, GroundBEV, LaneObservation
from common.safety import clamp


@dataclass
class ObstacleObservation:
    kind: str
    forward: float          # ground-contact distance ahead of the rear axle
    lateral: float          # +Y left
    width: float            # estimated width in metres
    confidence: float
    bbox: tuple[int, int, int, int] = (0, 0, 0, 0)
    debug: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "forward": round(self.forward, 3),
            "lateral": round(self.lateral, 3),
            "width": round(self.width, 3),
            "confidence": round(self.confidence, 3),
            "bbox": list(self.bbox),
        }


DEFAULT_CLASSES = {
    "cone": {
        "hsv_low": [5, 100, 80],
        "hsv_high": [30, 255, 255],
        "min_area_px": 8,
        "min_width_m": 0.12,
        "max_width_m": 0.90,
        "expected_width_m": 0.45,
        "width_tol_m": 0.35,
        "draw_color_bgr": [0, 140, 255],
    },
    "car": {
        "hsv_low": [90, 80, 40],
        "hsv_high": [130, 255, 255],
        "min_area_px": 30,
        "min_width_m": 0.70,
        "max_width_m": 2.80,
        "expected_width_m": 1.80,
        "width_tol_m": 0.60,
        "draw_color_bgr": [255, 80, 20],
    },
}


class ObstacleDetector:
    """Detect static cones/cars by colour in the camera image."""

    def __init__(self, camera: CameraModel, config: dict | None = None,
                 bev: GroundBEV | None = None) -> None:
        cfg = config or {}
        self.camera = camera
        self.config = cfg
        self.bev = bev or GroundBEV(camera)
        self.min_forward = float(cfg.get("min_forward_m", 6.0))
        self.max_forward = float(cfg.get("max_forward_m", 22.0))
        self.max_abs_lateral = float(cfg.get("max_abs_lateral_m", 3.8))
        self.memory_s = float(cfg.get("memory_s", 0.25))
        self.draw_debug = bool(cfg.get("draw_debug", True))
        # Image rows above the horizon contain sky, not road. A blue car and
        # the blue sky otherwise share the same hue range.
        self.horizon_row = int(round(
            camera.cy - camera.fy * math.tan(camera.pitch)))
        self.classes: dict[str, dict] = {}
        user_classes = cfg.get("classes", {})
        for kind, defaults in DEFAULT_CLASSES.items():
            merged = dict(defaults)
            if isinstance(user_classes, dict) and isinstance(user_classes.get(kind), dict):
                merged.update(user_classes[kind])
            merged["hsv_low"] = tuple(int(v) for v in merged["hsv_low"])
            merged["hsv_high"] = tuple(int(v) for v in merged["hsv_high"])
            self.classes[kind] = merged

        self._frame = 0
        self._last: dict[str, tuple[ObstacleObservation, float]] = {}

    def detect(self, bgr: np.ndarray | None,
               sim_time: float | None = None) -> list[ObstacleObservation]:
        self._frame += 1
        now = float(sim_time) if sim_time is not None else self._frame / 20.0
        if (bgr is None or bgr.ndim != 3
                or bgr.shape[0] != self.camera.height
                or bgr.shape[1] != self.camera.width):
            return []
        return self.detect_image(bgr, now)

    def detect_image(self, bgr: np.ndarray,
                     sim_time: float | None = None) -> list[ObstacleObservation]:
        now = float(sim_time) if sim_time is not None else self._frame / 20.0
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        found: list[ObstacleObservation] = []
        for kind, spec in self.classes.items():
            mask = cv2.inRange(hsv, spec["hsv_low"], spec["hsv_high"])
            # Exclude sky. The car body and cone are below this line.
            mask[:max(0, self.horizon_row + 2)] = 0
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            best: ObstacleObservation | None = None
            count, _labels, stats, _centroids = cv2.connectedComponentsWithStats(
                mask, connectivity=8)
            for index in range(1, count):
                x, y, width_px, height_px, area = stats[index]
                if area < spec["min_area_px"] or height_px < 2:
                    continue
                # Bottom centre is the ground-contact point. The object body
                # is above it, so do not use the BEV warp for a tall object.
                u = x + (width_px - 1) / 2.0
                v = y + height_px - 1
                forward, lateral = self.camera.unproject(u, v)
                if not (math.isfinite(forward) and math.isfinite(lateral)):
                    continue
                if forward < self.min_forward or forward > self.max_forward:
                    continue
                if abs(lateral) > self.max_abs_lateral:
                    continue
                width_m = float(width_px) * forward / self.camera.fx
                if width_m < spec["min_width_m"] or width_m > spec["max_width_m"]:
                    continue
                area_score = clamp(area / max(1.0, spec["min_area_px"] * 4.0),
                                   0.0, 1.0)
                width_score = math.exp(
                    -((width_m - spec["expected_width_m"])
                      / max(spec["width_tol_m"], 1e-3)) ** 2)
                confidence = clamp(0.45 + 0.35 * area_score + 0.20 * width_score,
                                   0.0, 1.0)
                observation = ObstacleObservation(
                    kind=kind,
                    forward=float(forward),
                    lateral=float(lateral),
                    width=width_m,
                    confidence=confidence,
                    bbox=(int(x), int(y), int(width_px), int(height_px)),
                    debug={"area_px": int(area)},
                )
                if best is None or observation.forward < best.forward:
                    best = observation
            if best is not None:
                self._last[kind] = (best, now)
                found.append(best)
            else:
                previous = self._last.get(kind)
                if previous is not None and now - previous[1] <= self.memory_s:
                    last, timestamp = previous
                    age = max(0.0, now - timestamp)
                    decayed = ObstacleObservation(
                        kind=last.kind,
                        forward=last.forward,
                        lateral=last.lateral,
                        width=last.width,
                        confidence=last.confidence
                        * math.exp(-age / max(self.memory_s / 2.0, 1e-3)),
                        bbox=last.bbox,
                        debug={**last.debug, "memory_age": round(age, 3)},
                    )
                    found.append(decayed)
                else:
                    self._last.pop(kind, None)
        found.sort(key=lambda obs: obs.forward)
        return found

    def draw(self, vis: np.ndarray | None,
             observations: list[ObstacleObservation]) -> np.ndarray | None:
        """Draw detections on the lane detector's ground BEV overlay."""
        if vis is None or not self.draw_debug:
            return vis
        for obs in observations:
            spec = self.classes.get(obs.kind, {})
            color = tuple(int(v) for v in spec.get("draw_color_bgr", [0, 255, 0]))
            col = int(round(self.bev.col_of(obs.lateral)))
            row = int(round(self.bev.row_of(obs.forward)))
            if not (0 <= col < self.bev.cols and 0 <= row < self.bev.rows):
                continue
            cv2.circle(vis, (col, row), 5, color, 1)
            cv2.putText(
                vis,
                f"{obs.kind} {obs.forward:.1f}m {obs.lateral:+.1f}",
                (max(2, col - 30), max(12, row - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                color,
                1,
                cv2.LINE_AA,
            )
        return vis


def obstacle_in_path(obs: ObstacleObservation, lane: LaneObservation,
                     lane_width: float, margin: float = 0.25,
                     path_offset: float = 0.0,
                     kappa_limit: float | None = None,
                     width_cap: float | None = None,
                     corridor_half_width: float | None = None) -> bool:
    """Whether an observed object overlaps the intended lane corridor.

    ``path_offset`` shifts the intended corridor laterally in the lane model
    (+left). E3.2 uses it to check the adjacent lane before a lane change and
    to keep the blocker out of the path once the shift is complete.
    ``kappa_limit`` optionally clips the extrapolated curvature for long-range
    path checks; short-arc curvature noise otherwise overwhelms the lateral
    offset at 10–20 m. ``width_cap`` limits a close-range bounding-box width
    that is inflated by clipping or perspective. ``corridor_half_width``
    replaces the lane half-width with a physical ego-vehicle half-width once
    the car is committed to an avoidance path.
    """
    if kappa_limit is None:
        lane_y = lane.y_at(obs.forward)
    else:
        limit = max(0.0, float(kappa_limit))
        kappa = clamp(lane.kappa, -limit, limit)
        ds = obs.forward - lane.reference_x
        lane_y = (lane.e + math.tan(lane.psi) * ds
                  + 0.5 * kappa * ds * ds)
    lane_y += float(path_offset)
    width = obs.width
    if width_cap is not None:
        width = min(width, max(0.0, float(width_cap)))
    half = (lane_width / 2.0 if corridor_half_width is None
            else max(0.0, float(corridor_half_width)))
    return abs(obs.lateral - lane_y) <= half + width / 2.0 - margin


def nearest_in_path(obstacles: list[ObstacleObservation], lane: LaneObservation,
                    lane_width: float, margin: float = 0.25,
                    path_offset: float = 0.0,
                    kappa_limit: float | None = None,
                    width_cap: float | None = None,
                    corridor_half_width: float | None = None) -> ObstacleObservation | None:
    candidates = [
        obs for obs in obstacles
        if obstacle_in_path(obs, lane, lane_width, margin, path_offset,
                            kappa_limit, width_cap, corridor_half_width)
    ]
    return min(candidates, key=lambda obs: obs.forward, default=None)


def obstacle_speed_limit(obs: ObstacleObservation, stop_distance: float,
                         decel: float) -> float:
    """Conservative constant-deceleration speed cap for a static obstacle."""
    remaining = max(0.0, obs.forward - stop_distance)
    return math.sqrt(max(0.0, 2.0 * max(decel, 1e-3) * remaining))


__all__ = [
    "ObstacleDetector",
    "ObstacleObservation",
    "nearest_in_path",
    "obstacle_in_path",
    "obstacle_speed_limit",
]
