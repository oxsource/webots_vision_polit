"""Ground-plane surround BEV from the four Webots cameras.

The front camera remains the lane detector's long-range sensor. This module
only builds a 360-degree debug view: every camera is projected onto the flat
road plane with its own pinhole model, and the four warps are blended into one
top-down image. The camera poses are fixed, so the pixel maps are built once
and only ``cv2.remap`` runs per frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math

import cv2
import numpy as np

from perception.lanes import CameraModel, LaneObservation, _rear_offset


def _camera_from_spec(spec: dict, fallback: dict | None = None) -> CameraModel:
    fallback = fallback or {}
    mount = spec.get("mount") or fallback.get("mount") or [3.2, 0.0, 1.3]
    return CameraModel(
        width=int(spec.get("w", spec.get("width", fallback.get("width", 640)))),
        height=int(spec.get("h", spec.get("height", fallback.get("height", 480)))),
        fov=float(spec.get("fov", fallback.get("fov", 1.2))),
        pitch=float(spec.get("pitch", fallback.get("pitch", 0.2))),
        yaw=float(spec.get("yaw", fallback.get("yaw", 0.0))),
        mount_x=float(mount[0]),
        mount_y=float(mount[1]),
        mount_z=float(mount[2]),
    )


@dataclass
class SurroundCamera:
    name: str
    model: CameraModel


@dataclass
class SurroundBEV:
    """A top-down image centred on the car, top = forward, left = left."""

    cameras: list[SurroundCamera]
    x_min: float = -18.0
    x_max: float = 18.0
    y_min: float = -18.0
    y_max: float = 18.0
    res: float = 0.06
    _maps: list = field(default_factory=list, init=False, repr=False)
    _rows: int = field(default=0, init=False, repr=False)
    _cols: int = field(default=0, init=False, repr=False)
    _lane_prev: tuple[float, float, float] | None = field(
        default=None, init=False, repr=False)
    _lane_prev_obs: "LaneObservation | None" = field(
        default=None, init=False, repr=False)
    _lane_miss: int = field(default=0, init=False, repr=False)

    def __post_init__(self) -> None:
        self._rows = max(1, int(round((self.x_max - self.x_min) / self.res)))
        self._cols = max(1, int(round((self.y_max - self.y_min) / self.res)))
        # Top row is the far forward edge, left column is +Y (car left).
        xs = self.x_max - (np.arange(self._rows) + 0.5) * self.res
        ys = self.y_max - (np.arange(self._cols) + 0.5) * self.res
        grid_x, grid_y = np.meshgrid(xs, ys, indexing="ij")
        for cam in self.cameras:
            model = cam.model
            u, v, valid = model.project_many(grid_x, grid_y)
            valid &= (np.isfinite(u) & np.isfinite(v)
                      & (u >= 0.0) & (u < model.width)
                      & (v >= 0.0) & (v < model.height))
            map_x = np.where(valid, u, -1.0).astype(np.float32)
            map_y = np.where(valid, v, -1.0).astype(np.float32)
            dist = np.hypot(grid_x - model.mount_x, grid_y - model.mount_y)
            # Prefer the camera physically closest to each ground cell; this
            # keeps the long-range front camera from smearing over the sides.
            weight = np.where(valid, 1.0 / (dist + 0.5), 0.0).astype(np.float32)
            self._maps.append((cam.name, map_x, map_y, weight))

    @classmethod
    def from_hello(cls, hello: dict, config: dict | None = None) -> "SurroundBEV | None":
        config = config or {}
        fallback = config.get("camera") or {}
        specs = hello.get("cameras")
        if not isinstance(specs, list) or not specs:
            # Older clients only send the front camera. Keep the run working
            # with a one-camera surround view instead of rejecting it.
            front = hello.get("camera") or {}
            specs = [{
                "name": "front",
                "w": front.get("w", fallback.get("width", 640)),
                "h": front.get("h", fallback.get("height", 480)),
                "fov": front.get("fov", fallback.get("fov", 1.2)),
                "mount": [fallback.get("mount_x", 3.2),
                          fallback.get("mount_y", 0.0),
                          fallback.get("mount_z", 1.3)],
                "yaw": fallback.get("yaw", 0.0),
                "pitch": fallback.get("pitch", 0.2),
            }]
        cameras = []
        for spec in specs:
            if not isinstance(spec, dict):
                continue
            name = str(spec.get("name", "camera"))
            cameras.append(SurroundCamera(name=name,
                                          model=_camera_from_spec(spec, fallback)))
        if not cameras:
            return None
        return cls(cameras=cameras)

    def _px(self, x: float, y: float) -> tuple[int, int]:
        row = int(round((self.x_max - x) / self.res - 0.5))
        col = int(round((self.y_max - y) / self.res - 0.5))
        return col, row

    def _lane_polyline(self, lane: dict, offset: float = 0.0) -> np.ndarray:
        ref = float(lane.get("reference_x", 7.0))
        e = float(lane.get("e", 0.0)) + offset
        psi = float(lane.get("psi", 0.0))
        kappa = float(lane.get("kappa", 0.0))
        points = []
        for s in np.arange(3.0, 31.0, 0.5):
            ds = float(s) - ref
            y = e + np.tan(psi) * ds + 0.5 * kappa * ds * ds
            points.append(self._px(float(s), float(y)))
        return np.asarray(points, np.int32)

    def _draw_lane(self, out: np.ndarray, lane: dict | None) -> None:
        if not lane or not lane.get("valid", True):
            return
        centre = self._lane_polyline(lane)
        if len(centre) > 1:
            cv2.polylines(out, [centre], False, (70, 230, 70), 2, cv2.LINE_AA)
        half = 1.75
        for sign, colour in ((-1.0, (60, 170, 255)), (1.0, (60, 170, 255))):
            edge = self._lane_polyline(lane, sign * half)
            if len(edge) > 1:
                cv2.polylines(out, [edge], False, colour, 1, cv2.LINE_AA)

    def _draw_ego(self, out: np.ndarray) -> None:
        body = np.asarray([
            self._px(-0.4, 0.8), self._px(3.1, 0.8),
            self._px(3.1, -0.8), self._px(-0.4, -0.8),
        ], np.int32)
        overlay = out.copy()
        cv2.fillPoly(overlay, [body], (55, 55, 55))
        cv2.addWeighted(overlay, 0.72, out, 0.28, 0.0, out)
        cv2.polylines(out, [body], True, (210, 210, 210), 1, cv2.LINE_AA)
        front = self._px(3.1, 0.0)
        left = self._px(2.45, 0.32)
        right = self._px(2.45, -0.32)
        cv2.fillPoly(out, [np.asarray([front, left, right], np.int32)],
                     (90, 200, 255), cv2.LINE_AA)

    def _yellow_points(self, view: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Ground-plane points on the yellow centre line, in car metres."""
        hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (10, 70, 70), (45, 255, 255))
        rows, cols = np.nonzero(mask)
        if rows.size == 0:
            return np.empty(0), np.empty(0)
        x = self.x_max - (rows.astype(np.float64) + 0.5) * self.res
        y = self.y_max - (cols.astype(np.float64) + 0.5) * self.res
        keep = (x >= 4.0) & (x <= 20.0) & (y >= -7.0) & (y <= 7.0)
        x, y = x[keep], y[keep]
        if x.size < 12:
            return x, y
        # One lateral median per 0.5 m longitudinal bin; dashes leave gaps.
        bins = np.floor(x / 0.5).astype(int)
        bx, by = [], []
        for key in np.unique(bins):
            vals = y[bins == key]
            if vals.size < 1:
                continue
            bx.append((key + 0.5) * 0.5)
            by.append(float(np.median(vals)))
        return np.asarray(bx), np.asarray(by)

    def lane_observation(self, frames: dict[str, np.ndarray],
                         reference_x: float = 7.0) -> "LaneObservation | None":
        """Fit the right-lane centre from the four-camera ground view.

        The front camera is the primary lane sensor, but on the first bend the
        car can point left of the tangent and lose the right white edge. The
        yellow centre line is still visible in the surround view; place the
        ego-lane centre 1.75 m to its right and fit over a much longer arc than
        the 2.7 m front-camera window. This is a fallback only: it is used when
        the front fit is invalid, off-lane, or curvature-noisy.
        """
        view = self.render(frames, lane=None)
        x, y = self._yellow_points(view)
        if x.size < 6 or x.max() - x.min() < 4.0:
            self._lane_miss += 1
            return self._held_lane()

        def fit(points_x, points_y):
            coeff = np.polyfit(points_x, points_y, 2)
            for _ in range(2):
                residual = points_y - np.polyval(coeff, points_x)
                keep = np.abs(residual) < max(0.25, 2.5 * float(
                    np.sqrt(np.mean(residual ** 2))))
                if keep.sum() < 12:
                    break
                coeff = np.polyfit(points_x[keep], points_y[keep], 2)
            residual = points_y - np.polyval(coeff, points_x)
            return coeff, float(np.sqrt(np.mean(residual ** 2)))

        coeff, rms = fit(x, y)
        e = float(np.polyval(coeff, reference_x)) - 1.75
        d1 = float(2.0 * coeff[0] * reference_x + coeff[1])
        psi = math.atan(d1)
        kappa = float(2.0 * coeff[0] / (1.0 + d1 * d1) ** 1.5)
        if not (abs(e) <= 2.8 and abs(psi) <= 1.0 and abs(kappa) <= 0.15):
            self._lane_miss += 1
            return self._held_lane()
        if rms > 0.45:
            self._lane_miss += 1
            return self._held_lane()
        # Temporal smoothing keeps the BEV line from twitching between dashes.
        if self._lane_prev is not None:
            pe, pp, pk = self._lane_prev
            if abs(e - pe) < 1.5:
                alpha = 0.45
                e = alpha * e + (1.0 - alpha) * pe
                psi = alpha * psi + (1.0 - alpha) * pp
                kappa = alpha * kappa + (1.0 - alpha) * pk
        self._lane_prev = (e, psi, kappa)
        self._lane_miss = 0
        conf = max(0.2, min(0.8, 0.15 + 0.04 * len(x) - rms))
        obs = LaneObservation(
            valid=True,
            e=e,
            psi=psi,
            kappa=kappa,
            confidence=conf,
            reference_x=reference_x,
            rear_offset=_rear_offset(e, psi, kappa, reference_x),
            lane_index=0,
            left_style="unknown",
            left_color="yellow",
            right_style="unknown",
            right_color="white",
            debug={"source": "surround", "points": int(len(x)),
                   "rms": round(rms, 3)},
        )
        self._lane_prev_obs = obs
        return obs

    def _held_lane(self) -> "LaneObservation | None":
        if self._lane_prev_obs is None or self._lane_miss > 40:
            return None
        conf = max(0.05, self._lane_prev_obs.confidence * (0.92 ** self._lane_miss))
        return replace(self._lane_prev_obs, confidence=conf)

    def render(self, frames: dict[str, np.ndarray],
               lane: dict | None = None) -> np.ndarray:
        acc = np.zeros((self._rows, self._cols, 3), np.float32)
        weight_sum = np.zeros((self._rows, self._cols), np.float32)
        for name, map_x, map_y, weight in self._maps:
            frame = frames.get(name)
            if frame is None:
                continue
            cam = next((item for item in self.cameras if item.name == name), None)
            if cam is not None and (frame.shape[0] != cam.model.height
                                    or frame.shape[1] != cam.model.width):
                continue
            warped = cv2.remap(
                frame, map_x, map_y, cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
            acc += warped.astype(np.float32) * weight[..., None]
            weight_sum += weight
        out = np.zeros((self._rows, self._cols, 3), np.uint8)
        covered = weight_sum > 1e-6
        out[covered] = np.clip(
            acc[covered] / weight_sum[covered, None], 0, 255).astype(np.uint8)
        # A four-camera rig still has a small blind spot directly in front of
        # the bonnet (the front camera is long-range, the side cameras are
        # blocked by the body). Fill it with asphalt grey instead of a black
        # hole, so the debug view reads as one continuous ground plane.
        out[~covered] = (52, 52, 52)
        self._draw_ego(out)
        self._draw_lane(out, lane)
        return out


__all__ = ["SurroundBEV", "SurroundCamera"]
