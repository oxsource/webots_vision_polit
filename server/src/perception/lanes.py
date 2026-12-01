"""Classical ego-lane detection on the flat stadium track.

Pipeline: camera model -> bird's-eye warp of the ground plane -> white mask ->
row-by-row tracking of the ego lane boundaries -> robust quadratic fit.
In the E3.0 dual-lane scene the adjacent lane's outer line is deliberately
outside the tracking windows; only the ego lane boundaries are fitted.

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

from common.safety import clamp


@dataclass
class CameraModel:
    width: int = 640
    height: int = 480
    fov: float = 1.2
    pitch: float = 0.20
    yaw: float = 0.0
    mount_x: float = 3.2
    mount_y: float = 0.0
    mount_z: float = 1.30

    def __post_init__(self) -> None:
        self.fx = (self.width / 2.0) / math.tan(self.fov / 2.0)
        self.fy = self.fx
        self.cx = (self.width - 1) / 2.0
        self.cy = (self.height - 1) / 2.0
        self._cp = math.cos(self.pitch)
        self._sp = math.sin(self.pitch)
        self._cy = math.cos(self.yaw)
        self._sy = math.sin(self.yaw)

    @classmethod
    def from_config(cls, config: dict | None) -> "CameraModel":
        config = config or {}
        fields = {
            "width": int(config.get("width", 640)),
            "height": int(config.get("height", 480)),
            "fov": float(config.get("fov", 1.2)),
            "pitch": float(config.get("pitch", 0.20)),
            "yaw": float(config.get("yaw", 0.0)),
            "mount_x": float(config.get("mount_x", 3.2)),
            "mount_y": float(config.get("mount_y", 0.0)),
            "mount_z": float(config.get("mount_z", 1.30)),
        }
        return cls(**fields)

    def _rotate(self, px: float, py: float, pz: float):
        """Vehicle-frame offset -> camera-frame coordinates (yaw then pitch)."""
        cx0 = self._cy * px + self._sy * py
        cy0 = -self._sy * px + self._cy * py
        cz0 = pz
        cam_x = self._cp * cx0 - self._sp * cz0
        cam_y = cy0
        cam_z = self._sp * cx0 + self._cp * cz0
        return cam_x, cam_y, cam_z

    def _unrotate(self, cam_x: float, cam_y: float, cam_z: float):
        """Camera-frame coordinates -> vehicle-frame offset."""
        cx0 = self._cp * cam_x + self._sp * cam_z
        cy0 = cam_y
        cz0 = -self._sp * cam_x + self._cp * cam_z
        px = self._cy * cx0 - self._sy * cy0
        py = self._sy * cx0 + self._cy * cy0
        return px, py, cz0

    def project(self, x: float, y: float, z: float = 0.0) -> tuple[float, float]:
        """Project a point in vehicle-frame metres to image pixels."""
        cam_x, cam_y, cam_z = self._rotate(
            x - self.mount_x, y - self.mount_y, z - self.mount_z)
        if cam_x <= 1e-6:
            return (float("nan"), float("nan"))
        u = self.cx - self.fx * cam_y / cam_x
        v = self.cy - self.fy * cam_z / cam_x
        return (u, v)

    def project_many(self, x, y, z: float = 0.0):
        """Vectorised project(); returns u, v and a validity mask."""
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        px = x - self.mount_x
        py = y - self.mount_y
        pz = z - self.mount_z
        cx0 = self._cy * px + self._sy * py
        cy0 = -self._sy * px + self._cy * py
        cz0 = pz
        cam_x = self._cp * cx0 - self._sp * cz0
        cam_y = cy0
        cam_z = self._sp * cx0 + self._cp * cz0
        valid = cam_x > 1e-6
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.cx - self.fx * cam_y / cam_x
            v = self.cy - self.fy * cam_z / cam_x
        u = np.where(valid, u, np.nan)
        v = np.where(valid, v, np.nan)
        return u, v, valid

    def unproject(self, u: float, v: float,
                  z: float = 0.0) -> tuple[float, float]:
        """Intersect the pixel ray with the horizontal plane ``z``."""
        cam_x = 1.0
        cam_y = (self.cx - u) / self.fx
        cam_z = (self.cy - v) / self.fy
        px, py, pz = self._unrotate(cam_x, cam_y, cam_z)
        if pz >= -1e-6:
            return (float("nan"), float("nan"))
        t = (z - self.mount_z) / pz
        return (self.mount_x + t * px, self.mount_y + t * py)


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
        self.matrix_inv = np.linalg.inv(self.matrix)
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


def _rear_offset(e: float, psi: float, kappa: float,
                 reference_x: float) -> float:
    """Lane-centre offset at the rear axle implied by a local lane model.

    Uses an osculating circle (or a straight line for kappa≈0) instead of
    extrapolating the quadratic 7 m backwards. Positive means the lane centre
    is left of the car, matching ``LaneObservation.e``.
    """
    if abs(kappa) < 1e-5:
        return e * math.cos(psi) - reference_x * math.sin(psi)
    radius = 1.0 / abs(kappa)
    sign = 1.0 if kappa > 0.0 else -1.0
    cx = reference_x - sign * radius * math.sin(psi)
    cy = e + sign * radius * math.cos(psi)
    return sign * (math.hypot(cx, cy) - radius)


@dataclass
class LaneObservation:
    valid: bool = False
    e: float = 0.0
    psi: float = 0.0
    kappa: float = 0.0
    confidence: float = 0.0
    reference_x: float = 7.0
    rear_offset: float = 0.0
    # Which lane the model is tracking: 0 = rightmost, 1 = the lane to its
    # left. In right-hand traffic the yellow centre line is the lane's left
    # boundary when it is in the right lane, and its right boundary when it is
    # in the left lane, so the marking colour labels the lane.
    lane_index: int = 0
    # What kind of marking bounds each side. A lane boundary is a white solid
    # line; the far side of a two-way road is a yellow line, usually dashed.
    # Reporting them separately is what lets a consumer treat a centre line as
    # a centre line instead of an ordinary boundary.
    left_style: str = "unknown"    # solid | dashed | unknown
    left_color: str = "unknown"    # white | yellow | unknown
    right_style: str = "unknown"
    right_color: str = "unknown"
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
        lane_width: float = 3.5,
        s_min: float = 6.8,
        s_max: float = 9.5,
        reference_x: float = 7.0,
        search_half_width: float = 0.75,
        # Only used when the primary window finds no ink: a wider search
        # recovers a line whose prediction drifted at a bend, without letting
        # normal frames slide onto the adjacent lane.
        search_half_width_fallback: float = 1.5,
        # The left/right marking labels are ambiguous inside a bend (the
        # tracker can swap them), so lane assignment is only allowed on
        # near-straight frames. A lane change is a straight-line manoeuvre.
        lane_index_kappa_max: float = 0.03,
        value_min: int = 140,
        saturation_max: int = 85,
        yellow_hue: tuple[int, int] = (12, 45),
        yellow_saturation_min: int = 90,
        yellow_value_min: int = 90,
        # Loose thresholds for measuring only: warping bleaches the paint, so
        # a strict mask reports the yellow centre line as white.
        yellow_saturation_soft: int = 55,
        yellow_value_soft: int = 70,
        smoothing: float = 0.55,
        memory_s: float = 0.5,
        line_bias: float = 0.0,
        bootstrap_curvature: float = 1.0 / 15.0,
        bootstrap_cooldown_s: float = 0.5,
        start_centered: bool = True,
        initial_offset: float = 0.0,
        # Re-acquisition must not lock onto the adjacent lane. After a loss,
        # a model whose rear-axle offset differs from the last reliable one by
        # more than this (a whole lane is 3.5 m) is rejected, and the tracker
        # keeps looking instead of following the wrong lane. Normal frame-to-
        # frame noise is not gated: this only runs when the short memory has
        # already expired.
        reassign_max_jump_m: float = 1.5,
        assignment_memory_s: float = 3.0,
        draw_debug: bool = True,
    ) -> None:
        self.camera = camera
        self.bev = GroundBEV(camera)
        self.lane_width = lane_width
        self.s_min = s_min
        self.s_max = s_max
        self.reference_x = reference_x
        self.search_half_width = search_half_width
        self.search_half_width_fallback = float(search_half_width_fallback)
        self.lane_index_kappa_max = float(lane_index_kappa_max)
        self.value_min = value_min
        self.saturation_max = saturation_max
        self.yellow_hue = yellow_hue
        self.yellow_saturation_min = yellow_saturation_min
        self.yellow_value_min = yellow_value_min
        self.yellow_saturation_soft = yellow_saturation_soft
        self.yellow_value_soft = yellow_value_soft
        self.smoothing = smoothing
        self.memory_s = memory_s
        self.line_bias = line_bias
        self.bootstrap_curvature = bootstrap_curvature
        self.bootstrap_cooldown_s = bootstrap_cooldown_s
        self.reassign_max_jump_m = reassign_max_jump_m
        self.assignment_memory_s = assignment_memory_s
        self.start_centered = start_centered
        self.initial_offset = float(initial_offset)
        self.draw_debug = draw_debug

        self._center: np.ndarray | None = None
        # E3.0 starts the car in a lane centre. Using that as the first-frame
        # prior avoids a single dashed/solid line being mistaken for the
        # opposite boundary before the tracker has any history. E3.2 creates a
        # second detector with a positive offset to track the adjacent left
        # lane during an empty-scene lane change.
        self._initial_prior = (
            np.array([0.0, 0.0, self.initial_offset], dtype=np.float64)
            if start_centered else None
        )
        self._last_conf = 0.0
        self._last_valid_t: float | None = None
        self._last_bootstrap_t = -1e9
        self._last_boot_score = 0.0
        self._frame = 0
        # Mark classification needs history: an 8 m view can sit entirely in
        # the gap of a dashed line, so a single frame says nothing.
        self._mark_hist: dict[str, list[tuple[int, int]]] = {"left": [], "right": []}
        # Lane assignment and the longer-lived reference used to reject a
        # re-acquisition into the adjacent lane.
        self._lane_index = 0
        self._lane_votes = 0
        self._held_rear: float | None = None
        # Preview-distance offset of the last reliable model. Rear-axle
        # offset alone is ambiguous at a bend: a left-lane re-acquisition can
        # have almost the same rear value as the lane being held. The preview
        # point is what the tracker actually has to continue from.
        self._held_e: float | None = None
        self._held_kappa: float | None = None
        self._held_t: float | None = None

    def reset(self, initial_offset: float | None = None) -> None:
        """Drop tracking history and re-seed the initial lane-centre prior."""
        if initial_offset is not None:
            self.initial_offset = float(initial_offset)
        self._center = None
        self._last_conf = 0.0
        self._last_valid_t = None
        self._last_bootstrap_t = -1e9
        self._last_boot_score = 0.0
        self._frame = 0
        self._mark_hist = {"left": [], "right": []}
        self._lane_index = 0
        self._lane_votes = 0
        self._held_rear = None
        self._held_e = None
        self._held_kappa = None
        self._held_t = None
        self._initial_prior = (
            np.array([0.0, 0.0, self.initial_offset], dtype=np.float64)
            if self.start_centered else None
        )

    def detect(self, bgr: np.ndarray | None, sim_time: float | None = None) -> LaneObservation:
        self._frame += 1
        now = float(sim_time) if sim_time is not None else self._frame / 20.0
        if (bgr is None or bgr.ndim != 3
                or bgr.shape[0] != self.camera.height
                or bgr.shape[1] != self.camera.width):
            return self._memory_only(now, {"reason": "bad_frame"})

        bev = self.bev.warp(bgr)
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        # Two masks: white markings (bright, unsaturated) and yellow ones
        # (bright, saturated, in the yellow hue band). Tracking runs on their
        # union; the split is kept so each line can be classified afterwards.
        white = cv2.inRange(
            hsv,
            (0, 0, self.value_min),
            (180, self.saturation_max, 255),
        )
        yellow = cv2.inRange(
            hsv,
            (self.yellow_hue[0], self.yellow_saturation_min, self.yellow_value_min),
            (self.yellow_hue[1], 255, 255),
        )
        valid_arr = self.bev.valid_mask()
        valid = valid_arr == 0
        white[valid] = 0
        yellow[valid] = 0
        # Two yellow masks on purpose. Tracking uses the strict one: a loose
        # threshold lets desaturated road pixels in, which drags the search
        # onto the wrong column. Measuring uses the loose one, because warping
        # bleaches the paint and the strict mask then misses the centre line.
        yellow_loose = cv2.inRange(
            hsv,
            (self.yellow_hue[0], self.yellow_saturation_soft, self.yellow_value_soft),
            (self.yellow_hue[1], 255, 255),
        )
        yellow_loose[valid] = 0
        mask = cv2.bitwise_or(white, yellow)
        ink = cv2.bitwise_or(white, yellow_loose)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        ink = cv2.morphologyEx(ink, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        # The same two masks in the original frame. Dash patterns are measured
        # here, not in the bird's-eye view: warping squeezes a line at 9 m down
        # to a few pixels, which is too coarse to see a 6 m gap in.
        hsv_img = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # The frame is darker than the warped view, so this threshold is its
        # own: reusing the BEV one drops the far end of every line.
        # Bright *and* neutral. Lowering the brightness alone let grey asphalt
        # (V 60-80, S 30-50) read as paint, which filled every dash gap.
        white_img = cv2.inRange(hsv_img, (0, 0, self.value_min - 40),
                                (180, 40, 255))
        # Inked/not-inked uses the strict yellow mask. The soft one also picks
        # up warm asphalt once the road is bare, which fills every gap in a
        # dashed line and makes it read as solid.
        mark_img = cv2.bitwise_or(
            white_img,
            cv2.inRange(
                hsv_img,
                (self.yellow_hue[0], self.yellow_saturation_min,
                 self.yellow_value_min),
                (self.yellow_hue[1], 255, 255),
            ),
        )
        # Colour only: the soft mask, because warping and distance wash the
        # paint out and the strict one misses the far end.
        yellow_img = cv2.inRange(
            hsv_img,
            (self.yellow_hue[0], self.yellow_saturation_soft, self.yellow_value_soft),
            (self.yellow_hue[1], 255, 255),
        )

        self._expire_memory(now)
        prior = self._center
        bootstrapped = False
        if prior is None and self._initial_prior is not None:
            prior = self._initial_prior
            self._initial_prior = None
        elif prior is None:
            prior = self._bootstrap(mask, self.bev.valid_mask(), now)
            bootstrapped = prior is not None
        left_pts, right_pts, stats = self._track(mask, prior, yellow)
        obs = self._fit(left_pts, right_pts, stats, now, prior, mark_img, yellow_img)
        if bootstrapped and obs.valid:
            obs.debug["bootstrap"] = float(round(self._last_boot_score, 3))
        if self.draw_debug:
            obs.vis = self._visualize(bev, mask, left_pts, right_pts, obs)
        return obs

    def _expire_memory(self, now: float) -> None:
        if (self._center is not None and self._last_valid_t is not None
                and now - self._last_valid_t > self.memory_s):
            self._center = None
            self._last_conf = 0.0
            self._last_valid_t = None

    def _bootstrap(self, mask: np.ndarray, valid: np.ndarray,
                   now: float) -> np.ndarray | None:
        """Acquire a lane model without a prior (e.g. server restart on a curve).

        Scores a coarse grid of local quadratic models against the white mask,
        using only boundary samples that are inside the camera's BEV footprint.
        The lane-width prior and a mild "centre near the car" penalty reject the
        mirrored 4 m-off assignment when only one boundary is visible.
        """
        if now - self._last_bootstrap_t < self.bootstrap_cooldown_s:
            return None
        self._last_bootstrap_t = now
        if cv2.countNonZero(mask) < 40:
            return None
        dilated = cv2.dilate(mask, np.ones((3, 3), np.uint8))
        s_vals = np.arange(7.0, 10.01, 0.2)
        ds = s_vals - self.reference_x
        rows = np.rint(self.bev.row_of(s_vals)).astype(int)
        # Measured white-line centres sit slightly outboard of the geometric
        # lane boundary; the calibrated bias applies to both sides.
        half_width = self.lane_width / 2.0 + self.line_bias

        best_score = -1.0
        best = None
        r = self.reference_x
        for e0 in np.arange(-5.0, 5.01, 0.25):
            for psi0 in np.arange(-0.8, 0.81, 0.1):
                tanpsi = math.tan(psi0)
                base = e0 + tanpsi * ds
                for kappa0 in (-self.bootstrap_curvature, 0.0,
                               self.bootstrap_curvature):
                    rear = _rear_offset(e0, psi0, kappa0, r)
                    if abs(rear) > 1.5:
                        continue
                    # Same re-acquisition rule as `_fit`: a cold start soon
                    # after losing the lane must come back near the lane it
                    # lost, not one lane across.
                    center = base + 0.5 * kappa0 * ds * ds
                    hits = 0
                    visible = 0
                    for offset in (half_width, -half_width):
                        cols = np.rint(self.bev.col_of(center + offset)).astype(int)
                        inside = ((cols >= 0) & (cols < self.bev.cols)
                                  & (rows >= 0) & (rows < self.bev.rows))
                        if not inside.any():
                            continue
                        rr = rows[inside]
                        cc = cols[inside]
                        vv = valid[rr, cc] > 0
                        visible += int(vv.sum())
                        hits += int((dilated[rr, cc][vv] > 0).sum())
                    if visible < 8:
                        continue
                    score = hits / visible - 0.10 * abs(rear)
                    if score > best_score:
                        best_score = score
                        best = np.array([
                            0.5 * kappa0,
                            tanpsi - kappa0 * r,
                            e0 - tanpsi * r + 0.5 * kappa0 * r * r,
                        ])
        if best is None or best_score < 0.45:
            return None
        self._last_boot_score = float(best_score)
        return best

    def _columns_in(self, columns: np.ndarray, pred: float,
                    half: float) -> np.ndarray:
        c0 = int(round(self.bev.col_of(pred - half)))
        c1 = int(round(self.bev.col_of(pred + half)))
        lo, hi = min(c0, c1), max(c0, c1)
        lo, hi = max(0, lo), min(self.bev.cols - 1, hi)
        return columns[(columns >= lo) & (columns <= hi)]

    def _track(self, mask: np.ndarray, prior: np.ndarray | None = None,
               yellow: np.ndarray | None = None):
        step = 2
        r_near = int(round(self.bev.row_of(self.s_min)))
        r_far = int(round(self.bev.row_of(self.s_max)))
        rows = list(range(r_near, r_far, -step))
        if not rows:
            return [], [], {"rows": 0, "both": 0, "left": 0, "right": 0,
                            "mark": {"left": [0, 0], "right": [0, 0]}}

        s_values = [self.bev.s_of(r) for r in rows]
        prior = prior if prior is not None else self._center
        if prior is not None:
            y0 = float(np.polyval(prior, s_values[0]))
            slope0 = float(np.polyval(np.polyder(prior), s_values[0]))
        else:
            y0, slope0 = 0.0, 0.0

        track = {
            "left": [y0 + self.lane_width / 2.0, slope0],
            "right": [y0 - self.lane_width / 2.0, slope0],
        }
        points = {"left": [], "right": []}
        # [hits, of_which_yellow] per side: hits/rows is the mark's fill along
        # the view (solid ~1.0, dashed ~dash/(dash+gap)), and the yellow share
        # separates a centre line from a plain boundary.
        tally = {"left": [0, 0], "right": [0, 0]}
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
                group = np.empty(0, dtype=int)
                if columns.size:
                    group = self._columns_in(columns, pred, half)
                    if (not group.size
                            and self.search_half_width_fallback > half):
                        group = self._columns_in(
                            columns, pred, self.search_half_width_fallback)
                if group.size:
                    y = self.bev.y_of(float(np.median(group)))
                    if idx > 0:
                        slope = 0.75 * slope + 0.25 * ((y - track[side][0]) / ds)
                    track[side] = [y, slope]
                    points[side].append((s, y))
                    measured[side] = True
                    tally[side][0] += 1
                    if yellow is not None and yellow.size:
                        col = int(round(self.bev.col_of(y)))
                        rlo = max(0, row - 1)
                        rhi = min(yellow.shape[0], row + 2)
                        clo = max(0, col - 2)
                        chi = min(yellow.shape[1], col + 3)
                        if yellow[rlo:rhi, clo:chi].any():
                            tally[side][1] += 1
                else:
                    track[side] = [pred, slope * 0.98]
            if len(measured) == 2:
                both += 1

        return points["left"], points["right"], {
            "rows": len(rows), "both": both,
            "left": len(points["left"]), "right": len(points["right"]),
            "mark": tally,
        }

    def _mark_kind(self, cover: tuple[int, int, int] | None,
                   history: list[tuple[int, int]]) -> tuple[str, str, float]:
        """Classify one side's marking from accumulated fill and yellow share.

        Fill is how much of the fitted line was actually inked. The view is
        only ~2.7 m deep where the row scan looks, shorter than a dash cycle
        (3 m on, 6 m off), so a single frame that lands inside a dash reads as
        a solid line. Pooling over the wheel is what makes the duty cycle show
        up: at 5 m/s and 20 Hz, 60 frames span 15 m, over a whole dash cycle.
        """
        if not cover or cover[0] <= 0:
            return "unknown", "unknown", 0.0
        total, inked, yellow_hits = cover
        history.append((inked, total))
        # 60 frames at 5 m/s and 20 Hz spans 15 m, longer than the 9 m dash
        # cycle, so the pooled fill really is the duty cycle.
        del history[:-60]
        sum_inked = sum(i for i, _ in history)
        sum_total = sum(t for _, t in history)
        fill = sum_inked / sum_total if sum_total else 0.0
        # Style stays unclassified. It has been retried three times and each
        # time the number it depends on moved: with 0.9 m tiles the dashed line
        # read 0.75, with one 3 m box per dash it reads 0.77 while the solid
        # boundary reads 0.54 -- the order is wrong, because a 6.5 m sampling
        # window cannot contain a 9 m dash cycle and the samples fall where
        # they fall. Fill is reported so the next attempt starts from data.
        style = "unknown"
        # A white boundary carries no yellow at all, while a dashed centre
        # line is only inked on its dash, so 0.5 was right on the boundary and
        # flipped with the warping. Anything with a real yellow share is yellow.
        color = "yellow" if inked and yellow_hits / inked >= 0.25 else "white"
        return style, color, fill

    def _line_cover(self, coeff, mark: np.ndarray, yellow: np.ndarray,
                    s_lo: float, s_hi: float,
                    step: float = 0.1) -> tuple[int, int, int] | None:
        """Walk along a fitted line **in the original image** and count ink.

        The bird's-eye view is the wrong place to measure a dash pattern: at
        9 m a line is only ~4 warped pixels wide, so a 6 m gap and a solid line
        look alike. In the 640x480 frame the same line is still a dozen pixels
        across, which is what makes the gaps measurable.

        The lane is fitted in BEV coordinates, so each sample is mapped back
        through the inverse homography and probed there.
        """
        if coeff is None or mark is None or s_hi <= s_lo:
            return None
        inv = self.bev.matrix_inv
        height, width = mark.shape[:2]
        total = inked = yellow_hits = 0
        s = s_lo
        while s <= s_hi:
            y = float(np.polyval(coeff, s))
            col = self.bev.col_of(y)
            row = self.bev.row_of(s)
            denom = inv[2, 0] * col + inv[2, 1] * row + inv[2, 2]
            if abs(denom) < 1e-9:
                s += step
                continue
            u = int(round((inv[0, 0] * col + inv[0, 1] * row + inv[0, 2]) / denom))
            v = int(round((inv[1, 0] * col + inv[1, 1] * row + inv[1, 2]) / denom))
            if 0 <= u < width and 0 <= v < height:
                total += 1
                # Probe half-width scales with the frame: at 1280 px a 2 px
                # radius is only 0.05 m of road and misses the line when the
                # fit is off by a pixel or two.
                reach = max(2, int(round(width / 320.0)))
                sl = slice(max(0, u - reach), min(width, u + reach + 1))
                rows = slice(max(0, v - reach), min(height, v + reach + 1))
                if mark[rows, sl].any():
                    inked += 1
                    if yellow is not None and yellow[rows, sl].any():
                        yellow_hits += 1
            s += step
        return (total, inked, yellow_hits) if total else None

    def _update_lane_index(self, left_color: str, right_color: str) -> int:
        """Label the ego lane from which side the yellow centre line is on.

        Right-hand traffic: yellow on the left boundary means the ego is in
        the right lane; yellow on the right boundary means it is in the left
        lane. The label only changes after three consecutive agreeing frames,
        so one bleached or misclassified line cannot re-assign the lane.
        """
        candidate = None
        if left_color == "yellow" and right_color != "yellow":
            candidate = 0
        elif right_color == "yellow" and left_color != "yellow":
            candidate = 1
        if candidate is None:
            self._lane_votes = 0
            return self._lane_index
        if candidate == self._lane_index:
            self._lane_votes = 0
            return self._lane_index
        self._lane_votes += 1
        if self._lane_votes >= 3:
            self._lane_index = candidate
            self._lane_votes = 0
        return self._lane_index

    def _reassign_ok(self, e: float, rear: float, now: float) -> bool:
        """Reject a cold re-acquisition that lands in the adjacent lane.

        Both the preview offset and the rear-axle offset have to be near the
        last reliable model. A left-lane fit in a 15 m bend can have a small
        rear offset (the osculating arc puts it back on the axle), so checking
        rear alone used to let the detector jump a whole lane and then drag
        the reconstruction sideways.
        """
        if (self._held_t is None
                or now - self._held_t > self.assignment_memory_s):
            return True
        limit = self.reassign_max_jump_m
        if self._held_e is not None and abs(e - self._held_e) > limit:
            return False
        if (self._held_rear is not None
                and abs(rear - self._held_rear) > limit):
            return False
        return True

    def _last_kappa(self, reference_x: float) -> float | None:
        """Curvature of the model the new fit should stay continuous with."""
        center = self._center
        if center is not None:
            d1 = float(np.polyval(np.polyder(center), reference_x))
            return float(2.0 * center[0] / (1.0 + d1 * d1) ** 1.5)
        return self._held_kappa

    def _fit(self, left_pts, right_pts, stats: dict, now: float,
             prior: np.ndarray | None = None,
             mask: np.ndarray | None = None,
             yellow: np.ndarray | None = None,
             ) -> LaneObservation:
        left = np.asarray(left_pts, dtype=np.float64) if left_pts else None
        right = np.asarray(right_pts, dtype=np.float64) if right_pts else None
        left_coeff = right_coeff = None
        left_rms = right_rms = float("inf")
        if left is not None:
            left_coeff, left_rms = _robust_polyfit(left[:, 0], left[:, 1])
        if right is not None:
            right_coeff, right_rms = _robust_polyfit(right[:, 0], right[:, 1])

        old_kappa = self._last_kappa(self.reference_x)
        both = left_coeff is not None and right_coeff is not None
        mark = stats.get("mark") or {}
        # Fine sampling along the fitted lines when the mask is available; the
        # row tracker's tally is the fallback for callers without one.
        # 6.5-16 m spans a whole dash cycle, which is what the fill has to see.
        left_cover = self._line_cover(left_coeff, mask, yellow, 6.5, 16.0) \
            if mask is not None else None
        right_cover = self._line_cover(right_coeff, mask, yellow, 6.5, 16.0) \
            if mask is not None else None
        if left_cover is None and mark.get("left"):
            left_cover = (int(stats.get("rows") or 0), mark["left"][0], mark["left"][1])
        if right_cover is None and mark.get("right"):
            right_cover = (int(stats.get("rows") or 0), mark["right"][0], mark["right"][1])
        left_style, left_color, left_cover_v = self._mark_kind(
            left_cover, self._mark_hist["left"])
        right_style, right_color, right_cover_v = self._mark_kind(
            right_cover, self._mark_hist["right"])
        yellow_left = left_color == "yellow"
        yellow_right = right_color == "yellow"
        # The ego detector is anchored to the right lane. On the first bend
        # the car can point left of the tangent: the yellow centre line then
        # appears on the *right* of the image/BEV even though the car is still
        # in the right lane. Averaging the left-lane outer white line with the
        # yellow line used to produce a valid-looking left-lane model, which
        # then dragged the reconstruction across. Anchor instead to the yellow
        # line and place the ego centre on the correct side of it.
        ego = abs(self.initial_offset) < 1e-6
        held_lane = self._lane_index
        width_est = self.lane_width
        use_both = both
        anchored = False
        if both:
            center = 0.5 * (left_coeff + right_coeff)
            width_est = float(np.polyval(left_coeff, self.reference_x)
                              - np.polyval(right_coeff, self.reference_x))
            residual = 0.5 * (left_rms + right_rms)
            # The two-line average is right on a straight. At a bend the
            # tracker can pair the yellow centre line with the *adjacent*
            # lane's white edge (or swap their labels), and averaging then
            # invents a lane. If the yellow is on the wrong side of the held
            # lane, or both lines are yellow, fall back to the centre line
            # alone and place the ego centre on the held-lane side of it.
            consistent = (
                (held_lane == 0 and yellow_left and not yellow_right)
                or (held_lane == 1 and yellow_right and not yellow_left))
            if ego and not consistent and (yellow_left or yellow_right):
                if yellow_left and yellow_right:
                    line = (left_coeff if left_cover_v >= right_cover_v
                            else right_coeff)
                    residual = (left_rms if line is left_coeff else right_rms)
                elif yellow_left:
                    line = left_coeff
                    residual = left_rms
                else:
                    line = right_coeff
                    residual = right_rms
                center = line.copy()
                d1_line = float(np.polyval(np.polyder(line), self.reference_x))
                psi_line = math.atan(d1_line)
                vertical = ((self.lane_width / 2.0)
                            / max(math.cos(psi_line), 0.5)
                            + self.line_bias)
                center[-1] += (-vertical if held_lane == 0 else vertical)
                use_both = False
                anchored = True
            conf = self._confidence(stats, width_est, residual, both=use_both)
        elif left_coeff is not None or right_coeff is not None:
            line = left_coeff if left_coeff is not None else right_coeff
            d1_line = float(np.polyval(np.polyder(line), self.reference_x))
            psi_line = math.atan(d1_line)
            # Boundary lines are offset normal to the path; convert to a
            # vertical offset at the reference distance.
            vertical = ((self.lane_width / 2.0) / max(math.cos(psi_line), 0.5)
                        + self.line_bias)
            line_color = right_color if line is right_coeff else left_color
            if ego and line_color == "yellow":
                # Only the centre line is visible. It is a lane boundary, so
                # place the ego centre on the held-lane side of it instead of
                # trusting the tracker's left/right label, which swaps at a
                # bend.
                side = -1.0 if held_lane == 0 else 1.0
                anchored = True
            elif prior is not None:
                # Which side is this line on relative to the tracked centre?
                # This is more reliable than the row tracker's label and works
                # after a cold start with a large heading/offset error.
                side = -1.0 if float(np.polyval(line, self.reference_x)) >=                     float(np.polyval(prior, self.reference_x)) else 1.0
            else:
                side = -1.0 if left_coeff is not None else 1.0
            center = line.copy()
            center[-1] += side * vertical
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

        # Re-acquiring after the short memory expired is where the detector
        # used to lock onto the adjacent lane: the local fit is valid but its
        # centre is a whole lane sideways. A whole lane is 3.5 m, so reject a
        # rear-axle jump larger than `reassign_max_jump_m` from the last
        # reliable model; the pipeline then keeps the old lane (or stops)
        # instead of driving across. This is deliberately gated on `_center is
        # None`: normal frame-to-frame noise has no jump limit.
        if (self._center is None and self._held_e is not None
                and not anchored and not both):
            # After a loss, a lone white line is ambiguous: it may be the
            # adjacent lane's outer edge. Do not restart on it; wait for the
            # yellow centre line or both boundaries.
            return self._memory_only(now, {
                "reason": "no_yellow_reacquire", **stats})
        if self._center is None and not anchored:
            raw_e = float(np.polyval(center, self.reference_x))
            raw_rear = _rear_offset(raw_e, psi, kappa, self.reference_x)
            if not self._reassign_ok(raw_e, raw_rear, now):
                jump = (raw_e - self._held_e if self._held_e is not None
                        else raw_rear - (self._held_rear or 0.0))
                return self._memory_only(now, {
                    "reason": "reassign_jump",
                    "jump": round(jump, 3), **stats})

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
        psi = math.atan(d1)
        kappa = d2 / (1.0 + d1 * d1) ** 1.5
        # A short 2.7 m line fit cannot pin curvature on a 15 m bend: the
        # quadratic coefficient swings by more than the real 0.066 1/m from
        # frame to frame. That made the BEV line visibly kink and eventually
        # stop the car. Limit how fast curvature may change, then rebuild the
        # centre polynomial so e and psi are untouched.
        if old_kappa is not None:
            limit = 0.02
            kappa = clamp(kappa, old_kappa - limit, old_kappa + limit)
            d1 = math.tan(psi)
            a = 0.5 * kappa * (1.0 + d1 * d1) ** 1.5
            b = d1 - 2.0 * a * self.reference_x
            c = e - a * self.reference_x ** 2 - b * self.reference_x
            center = np.array([a, b, c], dtype=np.float64)
            self._center = center
        rear = _rear_offset(e, psi, kappa, self.reference_x)
        self._held_rear = rear
        self._held_e = e
        self._held_kappa = kappa
        self._held_t = now
        if both and abs(rear) > 1.5:
            conf *= 0.5
        if abs(kappa) <= self.lane_index_kappa_max and not anchored:
            self._update_lane_index(left_color, right_color)

        obs = LaneObservation(
            valid=True,
            e=e,
            psi=psi,
            kappa=kappa,
            confidence=conf,
            reference_x=self.reference_x,
            rear_offset=rear,
            lane_index=self._lane_index,
            left_style=left_style,
            left_color=left_color,
            right_style=right_style,
            right_color=right_color,
            debug={
                "rear_offset": round(rear, 3),
                "width": round(width_est, 3),
                "rows": stats.get("rows", 0),
                "both": stats.get("both", 0),
                "rms": round(0.5 * (left_rms + right_rms), 4)
                if both else round(min(left_rms, right_rms), 4),
                "sides": "both" if both else ("left" if left_coeff is not None else "right"),
                "lane_index": self._lane_index,
                "markings": {
                    "left": [left_style, left_color, round(left_cover_v, 2)],
                    "right": [right_style, right_color, round(right_cover_v, 2)],
                },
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
                lane_index=self._lane_index, debug=debug)
        age = max(0.0, now - self._last_valid_t)
        if age > self.memory_s:
            return LaneObservation(
                valid=False, confidence=0.0, reference_x=self.reference_x,
                lane_index=self._lane_index,
                debug={**debug, "memory_age": round(age, 3)})
        conf = self._last_conf * math.exp(-age / max(self.memory_s / 2.0, 1e-3))
        center = self._center
        d1 = float(np.polyval(np.polyder(center), self.reference_x))
        d2 = float(2.0 * center[0])
        e = float(np.polyval(center, self.reference_x))
        psi = math.atan(d1)
        kappa = d2 / (1.0 + d1 * d1) ** 1.5
        return LaneObservation(
            valid=True,
            e=e,
            psi=psi,
            kappa=kappa,
            confidence=conf,
            reference_x=self.reference_x,
            rear_offset=_rear_offset(e, psi, kappa, self.reference_x),
            lane_index=self._lane_index,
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
