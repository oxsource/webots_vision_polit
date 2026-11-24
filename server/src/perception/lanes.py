"""Classical lane detection on the flat M1 stadium track.

Pipeline: camera model -> bird's-eye warp of the ground plane -> white mask ->
row-by-row tracking of both lane boundaries -> robust quadratic fit.

The output is a local lane model expressed in the vehicle frame at
``reference_x`` metres ahead of the rear axle:

    y(s) = e + tan(psi) * (s - reference_x) + 0.5 * kappa * (s - reference_x)^2

with +Y left, so ``e > 0`` means the lane centre is left of the car.
``e`` is intentionally a preview-distance offset (not the rear-axle offset):
extrapolating a curve model 7 m back to the axle is numerically unstable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from safety import clamp


@dataclass
class CameraModel:
    width: int = 640
    height: int = 480
    fov: float = 1.2
    pitch: float = 0.20
    mount_x: float = 3.2
    mount_z: float = 1.30

    def __post_init__(self) -> None:
        self.fx = (self.width / 2.0) / math.tan(self.fov / 2.0)
        self.fy = self.fx
        self.cx = (self.width - 1) / 2.0
        self.cy = (self.height - 1) / 2.0
        self._cp = math.cos(self.pitch)
        self._sp = math.sin(self.pitch)

    @classmethod
    def from_config(cls, config: dict | None) -> "CameraModel":
        config = config or {}
        fields = {
            "width": int(config.get("width", 640)),
            "height": int(config.get("height", 480)),
            "fov": float(config.get("fov", 1.2)),
            "pitch": float(config.get("pitch", 0.20)),
            "mount_x": float(config.get("mount_x", 3.2)),
            "mount_z": float(config.get("mount_z", 1.30)),
        }
        return cls(**fields)

    def project(self, x: float, y: float, z: float = 0.0) -> tuple[float, float]:
        """Project a point in vehicle-frame metres to image pixels."""
        px = x - self.mount_x
        py = y
        pz = z - self.mount_z
        cam_x = self._cp * px - self._sp * pz
        cam_y = py
        cam_z = self._sp * px + self._cp * pz
        if cam_x <= 1e-6:
            return (float("nan"), float("nan"))
        u = self.cx - self.fx * cam_y / cam_x
        v = self.cy - self.fy * cam_z / cam_x
        return (u, v)


@dataclass
class GroundBEV:
    """Maps the flat ground plane around the car into a top-down image."""

    camera: CameraModel
    x_min: float = 6.0
    x_max: float = 22.0
    y_half: float = 7.0
    res: float = 0.04

    def __post_init__(self) -> None:
        self.rows = int(round((self.x_max - self.x_min) / self.res))
        self.cols = int(round(2.0 * self.y_half / self.res))
        corners = [
            (self.x_min, -self.y_half),
            (self.x_min, self.y_half),
            (self.x_max, self.y_half),
            (self.x_max, -self.y_half),
        ]
        src = np.asarray([self.camera.project(x, y) for x, y in corners],
                         dtype=np.float32)
        dst = np.asarray([
            (self.cols - 1.0, self.rows - 1.0),
            (0.0, self.rows - 1.0),
            (0.0, 0.0),
            (self.cols - 1.0, 0.0),
        ], dtype=np.float32)
        self.matrix = cv2.getPerspectiveTransform(src, dst)
        self._valid: np.ndarray | None = None

    def warp(self, frame: np.ndarray) -> np.ndarray:
        return cv2.warpPerspective(
            frame, self.matrix, (self.cols, self.rows),
            flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0),
        )

    def valid_mask(self) -> np.ndarray:
        if self._valid is None:
            ones = np.full((self.camera.height, self.camera.width), 255, np.uint8)
            self._valid = cv2.warpPerspective(
                ones, self.matrix, (self.cols, self.rows),
                flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                borderValue=0,
            )
        return self._valid

    def row_of(self, s: float) -> float:
        return (self.x_max - s) / self.res

    def s_of(self, row: float) -> float:
        return self.x_max - row * self.res

    def col_of(self, y: float) -> float:
        """Vehicle +Y (left) maps to the left side of the BEV image."""
        return (self.y_half - y) / self.res

    def y_of(self, col: float) -> float:
        return self.y_half - col * self.res


@dataclass
class LaneObservation:
    valid: bool = False
    e: float = 0.0
    psi: float = 0.0
    kappa: float = 0.0
    confidence: float = 0.0
    reference_x: float = 7.0
    debug: dict = field(default_factory=dict)
    vis: np.ndarray | None = field(default=None, repr=False)

    def y_at(self, x: float) -> float:
        """Lane-centre lateral offset at forward distance ``x`` (m, +left)."""
        ds = x - self.reference_x
        return self.e + math.tan(self.psi) * ds + 0.5 * self.kappa * ds * ds


def _robust_polyfit(s: np.ndarray, y: np.ndarray, degree: int = 2):
    if len(s) < 8:
        return None, float("inf")
    coeff = np.polyfit(s, y, degree)
    keep = np.ones(len(s), dtype=bool)
    rms = float("inf")
    for _ in range(2):
        residual = y - np.polyval(coeff, s)
        rms = float(np.sqrt(np.mean(residual[keep] ** 2)))
        limit = max(0.06, 2.5 * rms)
        keep = np.abs(residual) < limit
        if keep.sum() < 8:
            break
        coeff = np.polyfit(s[keep], y[keep], degree)
    residual = y[keep] - np.polyval(coeff, s[keep])
    rms = float(np.sqrt(np.mean(residual ** 2))) if keep.any() else float("inf")
    return coeff, rms


class LaneDetector:
    def __init__(
        self,
        camera: CameraModel,
        lane_width: float = 4.0,
        s_min: float = 6.8,
        s_max: float = 9.5,
        reference_x: float = 7.0,
        search_half_width: float = 0.75,
        value_min: int = 140,
        saturation_max: int = 85,
        smoothing: float = 0.55,
        memory_s: float = 0.5,
        draw_debug: bool = True,
    ) -> None:
        self.camera = camera
        self.bev = GroundBEV(camera)
        self.lane_width = lane_width
        self.s_min = s_min
        self.s_max = s_max
        self.reference_x = reference_x
        self.search_half_width = search_half_width
        self.value_min = value_min
        self.saturation_max = saturation_max
        self.smoothing = smoothing
        self.memory_s = memory_s
        self.draw_debug = draw_debug

        self._center: np.ndarray | None = None
        self._last_conf = 0.0
        self._last_valid_t: float | None = None
        self._frame = 0

    def detect(self, bgr: np.ndarray | None, sim_time: float | None = None) -> LaneObservation:
        self._frame += 1
        now = float(sim_time) if sim_time is not None else self._frame / 20.0
        if (bgr is None or bgr.ndim != 3
                or bgr.shape[0] != self.camera.height
                or bgr.shape[1] != self.camera.width):
            return self._memory_only(now, {"reason": "bad_frame"})

        bev = self.bev.warp(bgr)
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(
            hsv,
            (0, 0, self.value_min),
            (180, self.saturation_max, 255),
        )
        mask[self.bev.valid_mask() == 0] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        left_pts, right_pts, stats = self._track(mask)
        obs = self._fit(left_pts, right_pts, stats, now)
        if self.draw_debug:
            obs.vis = self._visualize(bev, mask, left_pts, right_pts, obs)
        return obs

    def _track(self, mask: np.ndarray):
        step = 2
        r_near = int(round(self.bev.row_of(self.s_min)))
        r_far = int(round(self.bev.row_of(self.s_max)))
        rows = list(range(r_near, r_far, -step))
        if not rows:
            return [], [], {"rows": 0, "both": 0, "left": 0, "right": 0}

        s_values = [self.bev.s_of(r) for r in rows]
        if self._center is not None:
            y0 = float(np.polyval(self._center, s_values[0]))
            slope0 = float(np.polyval(np.polyder(self._center), s_values[0]))
        else:
            y0, slope0 = 0.0, 0.0

        track = {
            "left": [y0 + self.lane_width / 2.0, slope0],
            "right": [y0 - self.lane_width / 2.0, slope0],
        }
        points = {"left": [], "right": []}
        both = 0
        half = self.search_half_width
        ds = step * self.bev.res

        for idx, row in enumerate(rows):
            s = s_values[idx]
            band = mask[max(0, row - 1):row + 2]
            if band.size == 0:
                continue
            columns = np.nonzero(band.max(axis=0))[0]
            measured = {}
            for side in ("left", "right"):
                pred, slope = track[side]
                if idx > 0:
                    pred = pred + slope * ds
                if columns.size:
                    c0 = int(round(self.bev.col_of(pred - half)))
                    c1 = int(round(self.bev.col_of(pred + half)))
                    lo, hi = min(c0, c1), max(c0, c1)
                    lo, hi = max(0, lo), min(mask.shape[1] - 1, hi)
                    group = columns[(columns >= lo) & (columns <= hi)]
                else:
                    group = np.empty(0, dtype=int)
                if group.size:
                    y = self.bev.y_of(float(np.median(group)))
                    if idx > 0:
                        slope = 0.75 * slope + 0.25 * ((y - track[side][0]) / ds)
                    track[side] = [y, slope]
                    points[side].append((s, y))
                    measured[side] = True
                else:
                    track[side] = [pred, slope * 0.98]
            if len(measured) == 2:
                both += 1

        return points["left"], points["right"], {
            "rows": len(rows), "both": both,
            "left": len(points["left"]), "right": len(points["right"]),
        }

    def _fit(self, left_pts, right_pts, stats: dict, now: float) -> LaneObservation:
        left = np.asarray(left_pts, dtype=np.float64) if left_pts else None
        right = np.asarray(right_pts, dtype=np.float64) if right_pts else None
        left_coeff = right_coeff = None
        left_rms = right_rms = float("inf")
        if left is not None:
            left_coeff, left_rms = _robust_polyfit(left[:, 0], left[:, 1])
        if right is not None:
            right_coeff, right_rms = _robust_polyfit(right[:, 0], right[:, 1])

        width_est = self.lane_width
        both = left_coeff is not None and right_coeff is not None
        if both:
            center = 0.5 * (left_coeff + right_coeff)
            width_est = float(np.polyval(left_coeff, self.reference_x)
                              - np.polyval(right_coeff, self.reference_x))
            residual = 0.5 * (left_rms + right_rms)
            conf = self._confidence(stats, width_est, residual, both=True)
        elif left_coeff is not None or right_coeff is not None:
            line = left_coeff if left_coeff is not None else right_coeff
            offset = -self.lane_width / 2.0 if left_coeff is not None else self.lane_width / 2.0
            center = line.copy()
            center[-1] += offset
            residual = left_rms if left_coeff is not None else right_rms
            conf = self._confidence(stats, width_est, residual, both=False)
        else:
            return self._memory_only(now, {"reason": "no_line", **stats})

        d1 = float(np.polyval(np.polyder(center), self.reference_x))
        d2 = float(2.0 * center[0])
        psi = math.atan(d1)
        kappa = d2 / (1.0 + d1 * d1) ** 1.5
        if abs(kappa) > 0.35 or abs(psi) > 1.1:
            return self._memory_only(now, {
                "reason": "geometry", "kappa": round(kappa, 3),
                "psi": round(psi, 3), **stats})

        if (self._center is not None and self._last_valid_t is not None
                and now - self._last_valid_t < 0.3):
            alpha = self.smoothing
            center = alpha * center + (1.0 - alpha) * self._center
            conf = 0.5 * conf + 0.5 * self._last_conf
        self._center = center
        self._last_conf = conf
        self._last_valid_t = now

        e = float(np.polyval(center, self.reference_x))
        d1 = float(np.polyval(np.polyder(center), self.reference_x))
        d2 = float(2.0 * center[0])
        obs = LaneObservation(
            valid=True,
            e=e,
            psi=math.atan(d1),
            kappa=d2 / (1.0 + d1 * d1) ** 1.5,
            confidence=conf,
            reference_x=self.reference_x,
            debug={
                "width": round(width_est, 3),
                "rows": stats.get("rows", 0),
                "both": stats.get("both", 0),
                "rms": round(0.5 * (left_rms + right_rms), 4)
                if both else round(min(left_rms, right_rms), 4),
                "sides": "both" if both else ("left" if left_coeff is not None else "right"),
            },
        )
        return obs

    def _confidence(self, stats: dict, width: float, residual: float,
                    both: bool) -> float:
        rows = max(1, stats.get("rows", 1))
        if both:
            coverage = stats.get("both", 0) / rows
        else:
            coverage = max(stats.get("left", 0), stats.get("right", 0)) / rows
        width_score = math.exp(-((width - self.lane_width) / 0.6) ** 2)
        res_score = clamp(1.0 - residual / 0.15, 0.0, 1.0)
        conf = 0.75 * min(coverage / 0.5, 1.0) + 0.15 * width_score + 0.10 * res_score
        if not both:
            conf *= 0.55
        return clamp(conf, 0.0, 1.0)

    def _memory_only(self, now: float, debug: dict) -> LaneObservation:
        if self._center is None or self._last_valid_t is None:
            return LaneObservation(
                valid=False, confidence=0.0, reference_x=self.reference_x,
                debug=debug)
        age = max(0.0, now - self._last_valid_t)
        if age > self.memory_s:
            return LaneObservation(
                valid=False, confidence=0.0, reference_x=self.reference_x,
                debug={**debug, "memory_age": round(age, 3)})
        conf = self._last_conf * math.exp(-age / max(self.memory_s / 2.0, 1e-3))
        center = self._center
        d1 = float(np.polyval(np.polyder(center), self.reference_x))
        d2 = float(2.0 * center[0])
        return LaneObservation(
            valid=True,
            e=float(np.polyval(center, self.reference_x)),
            psi=math.atan(d1),
            kappa=d2 / (1.0 + d1 * d1) ** 1.5,
            confidence=conf,
            reference_x=self.reference_x,
            debug={**debug, "memory_age": round(age, 3)},
        )

    def _visualize(self, bev: np.ndarray, mask: np.ndarray, left_pts, right_pts,
                   obs: LaneObservation) -> np.ndarray:
        vis = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)
        vis = (vis * 0.55).astype(np.uint8)
        vis[mask > 0] = (0, 220, 0)
        for points, color in ((left_pts, (0, 0, 255)), (right_pts, (255, 0, 0))):
            for s, y in points[::3]:
                cv2.circle(vis, (int(round(self.bev.col_of(y))),
                                 int(round(self.bev.row_of(s)))), 1, color, -1)
        if obs.valid:
            for s in np.linspace(self.s_min, self.s_max, 60):
                y = obs.y_at(s)
                cv2.circle(vis, (int(round(self.bev.col_of(y))),
                                 int(round(self.bev.row_of(s)))), 1, (0, 255, 255), -1)
            sy = self.bev.row_of(self.reference_x)
            sx = self.bev.col_of(obs.e)
            cv2.drawMarker(vis, (int(round(sx)), int(round(sy))),
                           (255, 255, 0), cv2.MARKER_CROSS, 10, 1)
        lines = [
            f"e={obs.e:+.2f} psi={obs.psi:+.3f} k={obs.kappa:+.4f}",
            f"conf={obs.confidence:.2f} valid={int(obs.valid)}",
            f"{obs.debug}",
        ]
        for i, text in enumerate(lines[:2]):
            cv2.putText(vis, text, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (255, 255, 255), 1, cv2.LINE_AA)
        return vis
