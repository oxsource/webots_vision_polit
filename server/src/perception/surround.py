"""Ground-plane surround BEV from the four Webots cameras.

The front camera remains the lane detector's long-range sensor. This module
only builds a 360-degree debug view: every camera is projected onto the flat
road plane with its own pinhole model, and the four warps are blended into one
top-down image. The camera poses are fixed, so the pixel maps are built once
and only ``cv2.remap`` runs per frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from perception.lanes import CameraModel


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
