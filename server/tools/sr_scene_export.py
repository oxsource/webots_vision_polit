"""Export a recorded run to the neutral SR scene stream (three.js viewer input).

Reads only the offline artifacts (``control.jsonl`` + ``frames/``), never the
live server. The output is renderer-agnostic: world coordinates (Webots
X/Y ground plane, Z up), ego pose, radar points, tracked targets, the track
centreline and a small HUD payload. ``gps``/``yaw`` are the simulation's
localization (ground truth in this demo): they are a render scaffold only and
must never feed perception, planning or control.

Usage:
    python3 server/tools/sr_scene_export.py --run server/artifacts/run_...
    python3 -m http.server -d viewer_three 8000
    open http://localhost:8000/?scene=data/<run>/scene.json
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import random
import shutil
import struct
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

from eval.track import Track  # noqa: E402
from perception.radar import RadarFusion, RadarTarget, parse_targets  # noqa: E402

DEFAULT_OUT = ROOT / "viewer_three" / "data"
CONFIG_PATH = ROOT / "server" / "config.json"


def load_radar_config() -> dict:
    if not CONFIG_PATH.exists():
        return {}
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    radar = data.get("radar")
    return radar if isinstance(radar, dict) else {}


def load_lane_width() -> float:
    if not CONFIG_PATH.exists():
        return 4.0
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        return float((data.get("lane") or {}).get("width", 4.0))
    except (OSError, json.JSONDecodeError, TypeError, ValueError):
        return 4.0


def load_lane_reference() -> float:
    if not CONFIG_PATH.exists():
        return 7.0
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        return float((data.get("lane") or {}).get("reference_x", 7.0))
    except (OSError, json.JSONDecodeError, TypeError, ValueError):
        return 7.0


def load_sensor_meta() -> dict:
    """Sensor fields shown by the SR coverage overlays (config + proto)."""
    camera_fov = 1.2
    radar_range = 80.0
    radar_fov = 1.6  # VisionCar.proto Radar.horizontalFieldOfView
    recognition_range = 80.0  # VisionCar.proto Camera Recognition.maxRange
    if CONFIG_PATH.exists():
        try:
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            camera_fov = float((data.get("camera") or {}).get("fov", camera_fov))
            radar = data.get("radar") or {}
            radar_range = float(radar.get("max_range_m", radar_range))
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            pass
    return {"camera_hfov_rad": camera_fov, "radar_hfov_rad": radar_fov,
            "radar_range_m": radar_range,
            "recognition_range_m": recognition_range}


def read_trace(run_dir: Path) -> list[dict]:
    path = run_dir / "control.jsonl"
    records: list[dict] = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(record, dict):
                continue
            if record.get("gps") is None or record.get("yaw") is None:
                continue
            records.append(record)
    return records


def read_run_meta(run_dir: Path) -> dict:
    """The hello metadata the server stored for this run, if any."""
    path = run_dir / "run.json"
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return data if isinstance(data, dict) else {}


def frame_files(run_dir: Path) -> dict[int, Path]:
    frames: dict[int, Path] = {}
    frame_dir = run_dir / "frames"
    if not frame_dir.exists():
        return frames
    for path in frame_dir.glob("*.jpg"):
        try:
            frames[int(path.stem)] = path
        except ValueError:
            continue
    return frames


def overlay_files(run_dir: Path) -> dict[int, Path]:
    """Per-frame lane BEV overlays, keyed by the sequence they were drawn for."""
    overlays: dict[int, Path] = {}
    overlay_dir = run_dir / "overlays"
    if not overlay_dir.exists():
        return overlays
    for path in overlay_dir.glob("*.jpg"):
        try:
            overlays[int(path.stem)] = path
        except ValueError:
            continue
    return overlays


def surround_files(run_dir: Path) -> dict[int, Path]:
    """Per-frame four-camera ground BEV images, keyed by sequence."""
    surrounds: dict[int, Path] = {}
    surround_dir = run_dir / "surround"
    if not surround_dir.exists():
        return surrounds
    for path in surround_dir.glob("*.jpg"):
        try:
            surrounds[int(path.stem)] = path
        except ValueError:
            continue
    return surrounds


class Centerline:
    """Map-assisted centreline used for coarse object heading and playback."""

    def __init__(self, spacing: float = 1.0) -> None:
        track = Track.load()
        samples = track.sample(spacing)
        self.x = samples.x
        self.y = samples.y
        self.yaw = samples.yaw
        half = track.road_width / 2.0
        self.left = self._offset(half)
        self.right = self._offset(-half)
        self.shoulder_left = self._offset(half + 2.5)
        self.shoulder_right = self._offset(-(half + 2.5))

    def _offset(self, offset: float) -> list[list[float]]:
        return [[round(x - offset * math.sin(yaw), 3),
                 round(y + offset * math.cos(yaw), 3), 0.02]
                for x, y, yaw in zip(self.x, self.y, self.yaw)]

    def nearest_yaw(self, x: float, y: float) -> float:
        best = None
        best_yaw = 0.0
        for px, py, yaw in zip(self.x, self.y, self.yaw):
            d2 = (px - x) ** 2 + (py - y) ** 2
            if best is None or d2 < best:
                best = d2
                best_yaw = yaw
        return best_yaw

    def points(self) -> list[list[float]]:
        return [[round(x, 3), round(y, 3), 0.02]
                for x, y in zip(self.x, self.y)]


def box_dims(kind: str, width: float) -> tuple[float, float]:
    """(length, height) for a target box; width comes from the observation."""
    if kind == "car":
        return 4.4, 1.5
    if kind == "cone":
        return max(0.3, width), 0.7
    return max(1.0, width), 0.9


def to_world(ex: float, ey: float, yaw: float,
             forward: float, lateral: float) -> tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (ex + forward * cos_yaw - lateral * sin_yaw,
            ey + forward * sin_yaw + lateral * cos_yaw)


def _median_filter(values: list[float], radius: int) -> list[float]:
    out = []
    for i in range(len(values)):
        window = sorted(values[max(0, i - radius):min(len(values), i + radius + 1)])
        out.append(window[len(window) // 2])
    return out


def _drop_repeats(points: list[list[float]]) -> list[list[float]]:
    """Drop consecutive points that round to the same position."""
    out: list[list[float]] = []
    for point in points:
        if out and point[0] == out[-1][0] and point[1] == out[-1][1]:
            continue
        out.append(point)
    return out


def _align_headings(seg: list[list[float]], half: int = 2) -> list[list[float]]:
    """Set each stored heading to the tangent of the stored positions.

    The profile is swept along ``heading``; if it disagrees with the direction
    the points actually move, a constant-offset strip (the 1.75 m centre line)
    is pushed sideways by that angle. The fit's heading drifted up to ~5 deg
    from the path on the bend, so the painted line meandered ~0.18 m. The
    chord over +-half samples is the tangent the drawn centreline really has.
    Positions are untouched.
    """
    n = len(seg)
    if n < 3:
        return seg
    out: list[list[float]] = []
    for i, point in enumerate(seg):
        lo = max(0, i - half)
        hi = min(n - 1, i + half)
        heading = math.atan2(seg[hi][1] - seg[lo][1],
                             seg[hi][0] - seg[lo][0])
        out.append([point[0], point[1], round(heading, 4), *point[3:]])
    return out


def _banded2_factor(main: list[float], off1: list[float],
                    off2: list[float]) -> tuple[list[float], list[float], list[float]]:
    """LDL^T factor of a symmetric positive-definite pentadiagonal matrix."""
    n = len(main)
    l1 = [0.0] * n
    l2 = [0.0] * n
    diag = [0.0] * n
    for k in range(n):
        value = main[k]
        if k >= 1:
            value -= l1[k] * l1[k] * diag[k - 1]
        if k >= 2:
            value -= l2[k] * l2[k] * diag[k - 2]
        diag[k] = value
        if k + 1 < n:
            value = off1[k]
            if k >= 1:
                value -= l2[k + 1] * l1[k] * diag[k - 1]
            l1[k + 1] = value / diag[k]
        if k + 2 < n:
            l2[k + 2] = off2[k] / diag[k]
    return l1, l2, diag


def _banded2_solve(l1: list[float], l2: list[float], diag: list[float],
                   rhs: list[float]) -> list[float]:
    """Solve a factored pentadiagonal system in O(n)."""
    n = len(rhs)
    z = [0.0] * n
    for i in range(n):
        value = rhs[i]
        if i >= 1:
            value -= l1[i] * z[i - 1]
        if i >= 2:
            value -= l2[i] * z[i - 2]
        z[i] = value
    y = [z[i] / diag[i] for i in range(n)]
    out = [0.0] * n
    for i in range(n - 1, -1, -1):
        value = y[i]
        if i + 1 < n:
            value -= l1[i + 1] * out[i + 1]
        if i + 2 < n:
            value -= l2[i + 2] * out[i + 2]
        out[i] = value
    return out


def _spline_smooth(seg: list[list[float]], lam: float = 1.0
                   ) -> list[list[float]]:
    """Global smoothing spline: penalised second difference along the road.

    The local quadratic fit still lets the grid's metre-scale lateral noise
    through as curvature spikes (measured |kappa| p95 0.10 / max 0.14 on a bend
    whose true value is 0.067). A per-segment Whittaker smoother is a single
    global least-squares problem over the whole centreline:

        min  sum_i |p_i - q_i|^2 + lam * sum_i |q_{i-1} - 2 q_i + q_{i+1}|^2

    A = I + lam * D^T D is pentadiagonal and symmetric, so this stays O(n) and
    keeps the exporter free of numpy. Positions move by centimetres; the
    second-difference penalty removes the sparse curvature spikes, which is
    what reads as a kink in the swept road. The stored heading is taken from
    the smoothed positions (same +-2 sample chord as ``_align_headings``) so
    the profile sweep can never shear against its own centreline.
    """
    n = len(seg)
    if n < 6 or lam <= 0.0:
        return seg
    main = [0.0] * n
    off1 = [0.0] * (n - 1)
    off2 = [0.0] * (n - 2)
    for j in range(n):
        edge = 6.0 if 2 <= j <= n - 3 else (5.0 if j in (1, n - 2) else 1.0)
        main[j] = 1.0 + lam * edge
    for j in range(n - 1):
        off1[j] = lam * (-4.0 if 1 <= j <= n - 3 else -2.0)
    for j in range(n - 2):
        off2[j] = lam
    l1, l2, diag = _banded2_factor(main, off1, off2)
    xs = _banded2_solve(l1, l2, diag, [p[0] for p in seg])
    ys = _banded2_solve(l1, l2, diag, [p[1] for p in seg])
    out: list[list[float]] = []
    for i, point in enumerate(seg):
        lo = max(0, i - 2)
        hi = min(n - 1, i + 2)
        heading = math.atan2(ys[hi] - ys[lo], xs[hi] - xs[lo])
        if 0 < i < n - 1:
            a = math.atan2(ys[i] - ys[i - 1], xs[i] - xs[i - 1])
            b = math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i])
            ds = 0.5 * (math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
                        + math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]))
            kappa = (((b - a + math.pi) % (2.0 * math.pi)) - math.pi) / max(ds, 1e-6)
        else:
            kappa = point[4] if len(point) > 4 else 0.0
        out.append([round(xs[i], 3), round(ys[i], 3), round(heading, 4),
                    point[3], round(kappa, 4)])
    return out


def _median_points(seg: list[list[float]], radius: int) -> list[list[float]]:
    """Median-filter the binned centreline positions along the road.

    The binned line still carries isolated lateral jumps where the lane model
    drifted metres sideways on a bend while still observing every metre. Those
    pass the "no hole" test, so the road stays one piece, but they leave sharp
    kinks in the tangent -- the visible warp. A median over +-radius samples
    removes them without pulling the line away from where the car actually
    drove. Endpoints keep their value so a closed loop's seam still meets.
    """
    if radius <= 0 or len(seg) < 5:
        return seg
    xs = [p[0] for p in seg]
    ys = [p[1] for p in seg]
    out: list[list[float]] = []
    for i, point in enumerate(seg):
        if i < radius or i >= len(seg) - radius:
            out.append(point)
            continue
        wx = sorted(xs[i - radius:i + radius + 1])
        wy = sorted(ys[i - radius:i + radius + 1])
        candidate = [wx[len(wx) // 2], wy[len(wy) // 2], point[2], point[3]]
        # Medians of x and y can land on the same spot for neighbouring bins.
        # Drop the repeat: the ribbon sweep must never get a zero-length edge.
        if out and math.hypot(candidate[0] - out[-1][0],
                              candidate[1] - out[-1][1]) < 1e-6:
            continue
        out.append(candidate)
    return out


def _gauss_filter(values: list[float], sigma: float) -> list[float]:
    if sigma <= 0:
        return list(values)
    radius = max(1, int(3 * sigma))
    kernel = [math.exp(-0.5 * (k / sigma) ** 2) for k in range(-radius, radius + 1)]
    total = sum(kernel)
    kernel = [k / total for k in kernel]
    n = len(values)
    out = []
    for i in range(n):
        acc = 0.0
        for j, weight in enumerate(kernel):
            acc += values[min(n - 1, max(0, i + j - radius))] * weight
        out.append(acc)
    return out


def _unwrap(values: list[float]) -> list[float]:
    out = [values[0]] if values else []
    for value in values[1:]:
        delta = value - out[-1]
        while delta > math.pi:
            delta -= 2 * math.pi
        while delta < -math.pi:
            delta += 2 * math.pi
        out.append(out[-1] + delta)
    return out


def _linear_fit(ts: list[float], vs: list[float]) -> list[float] | None:
    """Least-squares ``[c0, c1]`` for ``v(t) = c0 + c1 t``."""
    n = len(ts)
    if n < 3:
        return None
    st = sum(ts)
    stt = sum(t * t for t in ts)
    sv = sum(vs)
    stv = sum(t * v for t, v in zip(ts, vs))
    det = n * stt - st * st
    if abs(det) < 1e-12:
        return None
    c1 = (n * stv - st * sv) / det
    c0 = (sv - c1 * st) / n
    return [c0, c1]


def _quadratic_fit(ts: list[float], vs: list[float]) -> list[float] | None:
    """Least-squares ``[c0, c1, c2]`` for ``v(t) = c0 + c1 t + c2 t^2``.

    Solved from the 3x3 normal equations with partial pivoting, so the
    exporter keeps no numpy dependency.
    """
    if len(ts) < 4:
        return None
    sums = [sum(t ** k for t in ts) for k in range(5)]
    a = [[sums[0], sums[1], sums[2]],
         [sums[1], sums[2], sums[3]],
         [sums[2], sums[3], sums[4]]]
    b = [sum(v * t ** k for v, t in zip(vs, ts)) for k in range(3)]
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        scale = m[col][col]
        m[col] = [v / scale for v in m[col]]
        for r in range(3):
            if r == col:
                continue
            factor = m[r][col]
            if factor:
                m[r] = [vr - factor * vc for vr, vc in zip(m[r], m[col])]
    return [m[0][3], m[1][3], m[2][3]]


def _resample(seg: list[list[float]], step: float = 0.5) -> list[list[float]]:
    """Linear resample a polyline to a fixed spacing.

    The bins are one cell wide, but the point inside each bin is a median, so
    spacing drifts between 0.2 and 0.7 m. Uneven spacing biases the local fit
    and destabilises the curvature estimate, which is read off the second
    derivative.
    """
    if len(seg) < 2 or step <= 0:
        return seg
    cum = [0.0]
    for i in range(1, len(seg)):
        cum.append(cum[-1] + math.hypot(seg[i][0] - seg[i - 1][0],
                                        seg[i][1] - seg[i - 1][1]))
    total = cum[-1]
    if total < step * 2:
        return seg
    out: list[list[float]] = []
    j = 0
    dist = 0.0
    while dist <= total + 1e-9:
        while j < len(cum) - 2 and cum[j + 1] < dist:
            j += 1
        span = cum[j + 1] - cum[j]
        t = 0.0 if span < 1e-9 else (dist - cum[j]) / span
        near = seg[j] if t < 0.5 else seg[j + 1]
        out.append([
            round(seg[j][0] + (seg[j + 1][0] - seg[j][0]) * t, 3),
            round(seg[j][1] + (seg[j + 1][1] - seg[j][1]) * t, 3),
            *near[2:],
        ])
        dist += step
    return out


class TracedRoad:
    """Road surface accumulated from ego-lane observations only.

    Every frame contributes the lane model sampled ahead of the car and
    transformed into the world; samples landing in the same coarse cell are
    averaged, so a cell holds the consensus of all frames that observed it and
    keeps its observation count for coverage rendering.

    Nothing in here touches the map. The inputs are the per-frame lane model
    (``e``/``psi``/``kappa``) plus the ego pose, so the drawn road is exactly
    what perception saw, on the part of the world the car has actually driven
    or looked at. Cells nobody looked at simply do not exist.

    ``heading`` is averaged with unit vectors, not with angles, because yaw
    wraps at ±pi on a closed loop.
    """

    def __init__(self, reference: float, cell: float = 0.5,
                 s_max: float = 12.0, step: float = 0.5,
                 lane_width: float = 3.5, spline_lambda: float = 1.0) -> None:
        self.reference = reference
        self.cell = cell
        self.s_min = reference  # never extrapolate behind the fit point
        self.s_max = s_max
        self.step = step
        self.lane_width = lane_width
        self.spline_lambda = spline_lambda
        self._cells: dict[tuple[int, int], list[float]] = {}
        self.samples = 0
        # Which lane the ego-lane model was tracking: 0 = right, 1 = left.
        # The road is a fixed 7 m profile anchored to the *right-lane* centre,
        # so a lane change must not move it. Marking colour says which side the
        # yellow centre line is on; it is the only lane label perception gives.
        self._lane_index = 0
        self._lane_candidate = 0
        self._lane_votes = 0

    def _lane_of(self, lane: dict) -> int:
        """Sticky ego-lane index from the colour of the fitted boundaries.

        Right-hand traffic: a yellow line on the ego lane's left is the road
        centre, so the ego is in the right lane; yellow on its right means the
        ego is in the left lane. One misclassified frame must not flip the
        assignment, so the change needs three consecutive frames.

        Newer traces carry the perception's own anchored lane index; prefer
        it, because it already has the continuous-e gate that keeps a bend
        from being mistaken for a lane change. Older traces fall back to the
        marking colours below.
        """
        if "lane_index" in lane:
            self._lane_index = int(lane["lane_index"])
            self._lane_votes = 0
            self._lane_candidate = self._lane_index
            return self._lane_index
        markings = lane.get("markings") or {}
        left = markings.get("left") or []
        right = markings.get("right") or []
        left_color = left[1] if len(left) > 1 else "unknown"
        right_color = right[1] if len(right) > 1 else "unknown"
        candidate: int | None = None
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
            self._lane_candidate = candidate
        return self._lane_index

    def add(self, ex: float, ey: float, yaw: float, lane: dict) -> None:
        if not lane.get("valid"):
            return
        e = float(lane.get("e", 0.0))
        psi = float(lane.get("psi", 0.0))
        kappa = float(lane.get("kappa", 0.0))
        lane_index = self._lane_of(lane)
        # Re-anchor the observation to the right-lane centre, which is the
        # profile's reference. When the ego is in the left lane its lane model
        # sits one lane to the left, so shift the start point back by one lane
        # along the normal. Otherwise a lane change drags the whole surface
        # sideways and leaves a 3.5 m fold at the transition.
        offset = -self.lane_width if lane_index == 1 else 0.0
        # Walk the lane as a constant-curvature arc starting at the fit point.
        # The lane model is a sideways polynomial in s, which is fine over the
        # fit window but diverges if extrapolated 20 m into a 15 m bend: the
        # point has to be integrated along arc length, not offset sideways
        # from a straight line (that was worth 20+ m of error at the far end).
        x = self.reference - offset * math.sin(psi)
        y = e + offset * math.cos(psi)
        heading = psi
        s = self.reference
        self._mark(ex, ey, yaw, x, y, heading)
        while s < self.s_max - 1e-9:
            ds = min(self.step, self.s_max - s)
            mid = heading + 0.5 * kappa * ds
            x += ds * math.cos(mid)
            y += ds * math.sin(mid)
            heading += kappa * ds
            s += ds
            self._mark(ex, ey, yaw, x, y, heading)

    def _mark(self, ex: float, ey: float, yaw: float,
              x: float, y: float, heading: float) -> None:
        wx, wy = to_world(ex, ey, yaw, x, y)
        key = (int(math.floor(wx / self.cell)), int(math.floor(wy / self.cell)))
        cos_h, sin_h = math.cos(heading + yaw), math.sin(heading + yaw)
        rec = self._cells.get(key)
        if rec is None:
            self._cells[key] = [wx, wy, cos_h, sin_h, 1.0]
        else:
            rec[0] += wx
            rec[1] += wy
            rec[2] += cos_h
            rec[3] += sin_h
            rec[4] += 1.0
        self.samples += 1

    def cells(self, min_obs: int = 1) -> list[list[float]]:
        """``[x, y, heading, observations]`` per cell, sorted for stable output."""
        out: list[list[float]] = []
        for key in sorted(self._cells):
            sx, sy, sc, ss, n = self._cells[key]
            if n < min_obs:
                continue
            out.append([round(sx / n, 2), round(sy / n, 2),
                        round(math.atan2(ss / n, sc / n), 4), int(n)])
        return out

    def segments(self, path: list[list[float]], max_gap: float = 2.5,
                 seam_gap: float = 5.0,
                 window_m: float = 20.0) -> list[list[list[float]]]:
        """Ordered, resampled centreline split wherever the road has a hole.

        Cells are a 2D grid, so one lane centre ends up as a two-cell-wide
        ribbon of points. Binning by arc length collapses the ribbon, but the
        median is wrong when a bin also holds an extrapolated look-ahead sample
        metres off the lane: averaging the two drags the centreline into the
        verge. Keep the sample closest to the car's own track instead.

        A hole is real information: nobody looked there, so the surface stops
        instead of bridging it with a made-up strip. That is measured by
        *missing arc length* between bins, not by the distance between their
        chosen points: on a bend the lane model can wander a couple of metres
        sideways while still observing every metre of road, and splitting on
        that lateral jump was what turned one road into two pieces. Fragments
        shorter than three samples are ordering debris, not road.
        """
        ordered = self._ordered(path)
        if not ordered:
            return []
        bins: dict[int, tuple[float, list]] = {}
        for s, lateral, cell in ordered:
            key = int(s // self.cell)
            best = bins.get(key)
            if best is None or lateral < best[0]:
                bins[key] = (lateral, cell)
        keys = sorted(bins)
        line: list[list[float]] = [bins[key][1] for key in keys]
        out: list[list[list[float]]] = []
        current = [line[0]]
        for i in range(1, len(line)):
            unobserved = (keys[i] - keys[i - 1]) * self.cell
            if unobserved > max_gap:
                out.append(current)
                current = [line[i]]
            else:
                current.append(line[i])
        out.append(current)
        # Close the loop: on a lap the first and last cell are neighbours in
        # the world but far apart in arc length, which would otherwise leave a
        # seam in a road that perception actually covered completely.
        if len(out) >= 2:
            head, tail = out[0][0], out[-1][-1]
            if math.hypot(head[0] - tail[0], head[1] - tail[1]) <= seam_gap:
                out[-1].extend(out[0])
                out.pop(0)
        return [self._fit(seg, window_m) for seg in out if len(seg) >= 3]

    def _fit(self, seg: list[list[float]],
             window_m: float) -> list[list[float]]:
        """Local quadratic fit: smooth position, tangent and curvature.

        The binned centreline still carries ~0.3 m of lateral noise per cell,
        which at 0.5 m spacing means a curvature sequence that swings between
        ±0.9 1/m -- physically impossible (the track's tightest bend is
        0.0667 1/m) and exactly the kink visible on screen.

        Fitting ``x(t), y(t)`` as quadratics over a ±window/2 slice and keeping
        the value at the centre gives a position that is smooth in first and
        second derivative without integrating anything, so there is no drift.
        A closed segment wraps its window around the seam.
        """
        if window_m <= 0 or len(seg) < 5:
            return seg
        seg = _resample(seg, self.cell)
        if len(seg) < 5:
            return seg
        # 2.5 m either side: wide enough to swallow the lane model's metre-scale
        # sideways drift, short enough not to round the 15 m bends.
        seg = _median_points(seg, max(2, int(round(2.5 / self.cell))))
        cum = [0.0]
        for i in range(1, len(seg)):
            cum.append(cum[-1] + math.hypot(seg[i][0] - seg[i - 1][0],
                                            seg[i][1] - seg[i - 1][1]))
        closed = math.hypot(seg[0][0] - seg[-1][0],
                            seg[0][1] - seg[-1][1]) <= 5.0
        half_span = window_m / 2.0
        pad = 0
        pts = seg
        if closed:
            pad = min(len(seg) // 3, 24)
            pts = seg[-pad:] + seg + seg[:pad]
        # Arc length of the padded list, continuing through the seam.
        run = [0.0]
        for i in range(1, len(pts)):
            run.append(run[-1] + math.hypot(pts[i][0] - pts[i - 1][0],
                                            pts[i][1] - pts[i - 1][1]))
        # Heading comes from the measurement, not from the fitted tangent. The
        # accumulated centreline carries ~0.3 m of lateral noise, so its second
        # derivative (what we were using for curvature) swings far wider than
        # any road: the perceived lane kappa reaches +-0.23 1/m while the
        # measured yaw, smoothed, stays inside +-0.08.
        sigma_steps = 2.0 / self.cell
        measured = _unwrap([p[2] for p in pts])
        measured = _gauss_filter(_median_filter(measured, 2), sigma_steps)
        out: list[list[float]] = []
        for k in range(pad, pad + len(seg)):
            anchor = run[k]
            lo, hi = 0, len(pts)
            while lo < hi:
                mid = (lo + hi) // 2
                if run[mid] < anchor - half_span:
                    lo = mid + 1
                else:
                    hi = mid
            start = lo
            lo, hi = 0, len(pts)
            while lo < hi:
                mid = (lo + hi) // 2
                if run[mid] <= anchor + half_span:
                    lo = mid + 1
                else:
                    hi = mid
            end = lo
            ts = [run[j] - anchor for j in range(start, end)]
            xs = [pts[j][0] for j in range(start, end)]
            ys = [pts[j][1] for j in range(start, end)]
            src = seg[k - pad] if pad else seg[k]
            cx = _quadratic_fit(ts, xs)
            cy = _quadratic_fit(ts, ys)
            hf = _linear_fit(ts, [measured[j] for j in range(start, end)])
            if cx is None or cy is None:
                out.append(src)
                continue
            dx, dy = cx[1], cy[1]
            norm = math.hypot(dx, dy)
            if norm < 1e-9:
                out.append(src)
                continue
            # Curvature comes from the measured heading (the perceived lane
            # kappa swings +-0.23 1/m, the measured yaw only +-0.08); the
            # strip's own heading stays the geometric tangent so the surface
            # never shears against its centreline.
            kappa = hf[1] if hf else 0.0
            out.append([round(cx[0], 2), round(cy[0], 2),
                        round(math.atan2(dy, dx), 4), src[3], round(kappa, 4)])
        # The quadratic is evaluated at the input positions, which the median
        # can leave bunched: a 1 cm step with a 2 degree heading change is an
        # effective curvature of 3 1/m. Sweeping the +6.2 m profile edge along
        # that folds it back over the road -- the visible flap. Resample the
        # fitted line to the cell size so the sweep always advances.
        out = _resample(out, self.cell)
        # The local fit is still per-point; a global spline removes the sparse
        # curvature spikes (the kinks) without moving the road sideways.
        out = _spline_smooth(out, self.spline_lambda)
        out = _align_headings(out, 2)
        return _drop_repeats(out)


    def _ordered(self, path: list[list[float]]
                 ) -> list[tuple[float, float, list]]:
        """``(arc length, lateral, cell)`` ordered by projection on the path.

        Sorting by the first passage of the nearest path sample breaks as soon
        as the cloud contains points the car has not driven: the lane model
        reaches past the nose, and on a bend those extrapolations drift metres
        to the side, so one physical place ends up with several arc lengths and
        the polyline jumps between branches (the visible breaks).

        Projecting every cell onto the driven polyline instead gives one
        monotone coordinate. The lateral offset rides along so ``segments`` can
        keep the sample that agrees with the car's track. Cells past the final
        sample clamp to the end: an unfinished lap stops there rather than
        inventing a straight chord across the last bend.
        """
        cells = self.cells()
        if not cells:
            return []
        if len(path) < 2:
            return [(float(i), 0.0, cell) for i, cell in enumerate(cells)]
        cum = [0.0]
        for i in range(1, len(path)):
            cum.append(cum[-1] + math.hypot(path[i][0] - path[i - 1][0],
                                            path[i][1] - path[i - 1][1]))

        def project(x: float, y: float) -> tuple[float, float]:
            best_d2 = float("inf")
            best_s = 0.0
            for i in range(len(path) - 1):
                ax, ay = path[i][0], path[i][1]
                dx = path[i + 1][0] - ax
                dy = path[i + 1][1] - ay
                length2 = dx * dx + dy * dy
                if length2 < 1e-12:
                    t = 0.0
                else:
                    t = ((x - ax) * dx + (y - ay) * dy) / length2
                    # Clamp to the segment. The lane model sees 7-12 m past
                    # the nose; extrapolating those cells along the last chord
                    # is a straight line across a bend (sagitta L^2/2R is
                    # ~5 m at 12 m and R=15), which leaves the tail floating
                    # metres off the road. Clamped, that tail folds into the
                    # final bin and the surface simply ends where the car did.
                    t = min(1.0, max(0.0, t))
                px, py = ax + t * dx, ay + t * dy
                d2 = (x - px) ** 2 + (y - py) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_s = cum[i] + t * math.sqrt(length2)
            return math.sqrt(best_d2), best_s

        out: list[tuple[float, float, list]] = []
        for cell in cells:
            lateral, s = project(cell[0], cell[1])
            out.append((s, lateral, cell))
        out.sort(key=lambda item: item[0])
        return out

    def score(self, spacing: float = 1.0) -> dict:
        """Lateral distance from each cell to the map centreline.

        This reads ``track.json`` and exists for offline evaluation only: the
        exporter never calls it while building the scene, and the result is
        reported, not stored.
        """
        track = Track.load()
        samples = track.sample(spacing)
        # Compare against the ego lane centre, not the road centreline: the
        # reconstructed surface is the lane the car actually drives in, which
        # sits lane_offset() off the road axis.
        lat = track.lane_offset()
        axis = [(x - lat * math.sin(yaw), y + lat * math.cos(yaw))
                for x, y, yaw in zip(samples.x, samples.y, samples.yaw)]
        errors = []
        for x, y, _, _ in self.cells():
            best = min((px - x) ** 2 + (py - y) ** 2 for px, py in axis)
            errors.append(math.sqrt(best))
        if not errors:
            return {"cells": 0}
        errors.sort()
        pick = lambda q: round(errors[min(len(errors) - 1, int(q * len(errors)))], 3)
        return {"cells": len(errors), "p50_m": pick(0.5), "p95_m": pick(0.95),
                "max_m": round(errors[-1], 3)}


# Roadside dressing. Model paths are relative to assets/kit-cidade-lowpoly/models/
# and every scale is a measured constant, not the kit's lot grid: glTF is Y-up
# with the front on -Z, the world is Z-up, and the kit is "toy" scale, so the
# renderer applies Rx(+90 deg) plus `yaw - 90 deg`, and each entry carries its
# own uniform scale (see docs/sr_render_contract.md §2).
#
# `setback_m` is measured from the lane centre, so it already includes the
# 1.75 m half-lane: a lamp at 4.6 m stands 2.85 m off the kerb.
# Road cross-section, swept along the reconstructed centreline. Each entry is
# (offset_m, height_m, material_of_the_strip_starting_here): offsets are metres
# left (+) of the lane centre, heights above the lane surface, and the material
# belongs to the strip between this point and the next one.
#
# A rigid tile cannot follow an arbitrary curve -- the wedge gap grows as
# L^2/(8R), so a 5.4 m tile on a 15 m bend leaves 24 cm of gap. Sweeping a
# profile gives a continuous surface at any curvature (see docs/asset_spec.md).
ROAD_PROFILE: tuple[tuple[float, float, str], ...] = (
    (7.20, 0.10, "grass"),
    (6.20, 0.10, "grass"),
    (6.20, 0.15, "pavement"),   # kerb face, pavement side
    (5.40, 0.15, "pavement"),
    (5.25, 0.16, "kerb"),
    (5.25, 0.02, "asphalt"),    # oncoming lane, outer edge
    # The simulator paints an 0.18 m line (track.json line_width) centred on
    # the lane axis; 0.10 m rendered thinner than reality and, being coplanar
    # with the asphalt, z-fought into a wavy edge. Lift it 1 cm and widen it.
    (1.84, 0.03, "marking"),    # centre line
    (1.66, 0.03, "asphalt"),
    (-1.75, 0.02, "asphalt"),   # ego lane, outer edge
    (-1.90, 0.16, "kerb"),
    (-1.90, 0.15, "pavement"),
    (-2.70, 0.15, "pavement"),
    (-2.70, 0.10, "grass"),
    (-3.70, 0.10, "grass"),
)
# Offsets are measured from the ego lane centre, and the ego lane is the right
# half of a two-lane road: the carriageway therefore runs from +5.25 (far side
# of the oncoming lane) to -1.75, i.e. 7 m wide with the axis at +1.75.

PROP_RULES: tuple[dict, ...] = (
    {
        "kind": "building",
        "models": (
            "residencial/casa_simples", "residencial/casa_sobrado",
            "residencial/casas_geminadas", "residencial/predio_alto",
            "residencial/predio_apartamentos", "comercial/banco",
            "comercial/escritorio", "comercial/loja_esquina",
            "comercial/mercado", "comercial/restaurante",
            "publicos/escola", "publicos/biblioteca", "publicos/posto_saude",
        ),
        "spacing_m": 30.0,
        "setback_m": (17.0, 24.0),
        "scale": 3.2,
        "yaw_deg": (0.0, 0.0),      # face the road
        "stagger": True,
    },
    {
        "kind": "tree",
        "models": ("vegetacao/araucaria", "vegetacao/buriti",
                   "vegetacao/ipe_amarelo", "vegetacao/arbustos"),
        "spacing_m": 15.0,
        "setback_m": (8.0, 12.0),
        "scale": 2.6,
        "yaw_deg": (0.0, 360.0),
        "stagger": True,
    },
    {
        "kind": "lamp",
        "models": ("mobiliario/poste_luz",),
        "spacing_m": 28.0,
        "setback_m": (4.6, 4.8),
        "scale": 2.8,
        "yaw_deg": (0.0, 0.0),
        "stagger": True,
    },
    {
        "kind": "signal",
        "models": ("mobiliario/semaforo",),
        "spacing_m": 110.0,
        "setback_m": (5.4, 5.8),
        "scale": 2.4,
        "yaw_deg": (0.0, 0.0),
        "stagger": False,
    },
    {
        "kind": "car",
        "models": ("veiculos/carro", "veiculos/taxi",
                   "veiculos/carro_eletrico", "veiculos/caminhao",
                   "veiculos/onibus"),
        "spacing_m": 58.0,
        "setback_m": (4.9, 5.2),
        "scale": 4.6,
        "yaw_deg": (0.0, 0.0),      # parked along the road
        "stagger": True,
    },
)


def _sample_at(seg: list[list[float]], dist: float) -> tuple[float, float, float]:
    """Interpolate (x, y, heading) at an arc length along a polyline."""
    acc = 0.0
    for i in range(1, len(seg)):
        step = math.hypot(seg[i][0] - seg[i - 1][0], seg[i][1] - seg[i - 1][1])
        if acc + step >= dist or i == len(seg) - 1:
            t = 0.0 if step < 1e-9 else (dist - acc) / step
            t = min(1.0, max(0.0, t))
            x = seg[i - 1][0] + (seg[i][0] - seg[i - 1][0]) * t
            y = seg[i - 1][1] + (seg[i][1] - seg[i - 1][1]) * t
            h0, h1 = seg[i - 1][2], seg[i][2]
            dh = h1 - h0
            while dh > math.pi:
                dh -= 2 * math.pi
            while dh < -math.pi:
                dh += 2 * math.pi
            return x, y, h0 + dh * t
        acc += step
    last = seg[-1]
    return last[0], last[1], last[2]


def place_props(segments: list[list[list[float]]], seed: int = 7) -> list[dict]:
    """Deterministic roadside placement along the reconstructed centreline.

    Placement is geometry, so it lives in the exporter: a renderer that had to
    invent its own dressing could not match another one. The same seed must
    give the same layout in every renderer (contract V5).
    """
    if not segments:
        return []
    main = max(segments, key=len)
    if len(main) < 10:
        return []
    total = 0.0
    for i in range(1, len(main)):
        total += math.hypot(main[i][0] - main[i - 1][0],
                            main[i][1] - main[i - 1][1])
    rng = random.Random(seed)
    props: list[dict] = []
    for rule in PROP_RULES:
        spacing = rule["spacing_m"]
        side = 1
        dist = 0.0 if rule["kind"] == "road" else spacing * 0.5
        while dist < total:
            x, y, heading = _sample_at(main, dist)
            setback = rng.uniform(*rule["setback_m"])
            yaw_jitter = math.radians(rng.uniform(*rule["yaw_deg"]))
            normal = heading + math.pi / 2.0
            px = x + math.cos(normal) * setback * side
            py = y + math.sin(normal) * setback * side
            # A prop faces the road it stands beside: left side faces -normal,
            # right side faces +normal. A parked car instead points along the
            # road, and trees get a free spin so they do not look cloned.
            facing = heading - math.pi / 2.0 if side > 0 \
                else heading + math.pi / 2.0
            if rule["kind"] in ("car", "road"):
                yaw = heading
            elif rule["kind"] == "building":
                yaw = facing
            else:
                yaw = facing + yaw_jitter
            entry = {
                "kind": rule["kind"],
                "model": rng.choice(rule["models"]),
                "x": round(px, 2),
                "y": round(py, 2),
                "z": rule.get("z", 0.0),
                "yaw": round(yaw, 4),
                "scale": rule["scale"],
                "side": side,
            }
            if "parts" in rule:
                entry["parts"] = list(rule["parts"])
            props.append(entry)
            dist += spacing
            if rule["stagger"]:
                side = -side
    return props


BLOCK_MANIFEST = ROOT / "track" / "scenery_blocks.json"
ASSET_ROOT = ROOT / "assets" / "kit-cidade-lowpoly" / "models"

# The viewer draws the ego as this kit model instead of a box, scaled to the
# length the simulator used. Copied into every run so the run stays self
# contained.
EGO_MODEL = "veiculos/caminhao"
EGO_LENGTH_M = 4.6


def _model_extent(model: str) -> tuple[float, float, float] | None:
    """Bounding box of a kit model in its own glTF axes (x, y=up, z)."""
    path = ASSET_ROOT / f"{model}.glb"
    if not path.is_file():
        return None
    try:
        with path.open("rb") as handle:
            magic, _, _ = struct.unpack("<4sII", handle.read(12))
            if magic != b"glTF":
                return None
            length, _ = struct.unpack("<II", handle.read(8))
            doc = json.loads(handle.read(length).decode("utf-8"))
    except (OSError, ValueError, struct.error):
        return None
    low = [1e9, 1e9, 1e9]
    high = [-1e9, -1e9, -1e9]
    for accessor in doc.get("accessors", []):
        if accessor.get("type") != "VEC3" or "min" not in accessor:
            continue
        for axis in range(3):
            low[axis] = min(low[axis], accessor["min"][axis])
            high[axis] = max(high[axis], accessor["max"][axis])
    if low[0] > 1e8:
        return None
    size = [high[i] - low[i] for i in range(3)]
    if min(size) < 1e-6:
        return None
    return (size[0], size[1], size[2])


def load_scenery_blocks() -> list[dict]:
    if not BLOCK_MANIFEST.is_file():
        return []
    try:
        data = json.loads(BLOCK_MANIFEST.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return []
    blocks = data.get("blocks")
    return blocks if isinstance(blocks, list) else []


def seen_block_ids(records: list[dict]) -> set[int]:
    """Which roadside blocks the camera actually reported at least once."""
    seen: set[int] = set()
    for record in records:
        for item in record.get("recognitions") or []:
            if not isinstance(item, dict):
                continue
            model = str(item.get("model", ""))
            if "#" not in model:
                continue  # road segments and other non-block solids
            tail = model.rsplit("#", 1)[1]
            try:
                seen.add(int(tail))
            except ValueError:
                continue
    return seen


def props_from_blocks(blocks: list[dict], seen: set[int]) -> list[dict]:
    """Props for the blocks the camera saw, scaled to the Webots box.

    The viewer must draw the same object the camera recognised, at the size the
    simulator used, otherwise the reconstructed scene is a different world.
    """
    props: list[dict] = []
    for block in blocks:
        try:
            index = int(block["id"])
        except (KeyError, TypeError, ValueError):
            continue
        if index not in seen:
            continue
        model = str(block.get("model", ""))
        if not model:
            continue
        extent = _model_extent(model)
        size = [float(v) for v in (block.get("size") or [1.0, 1.0, 1.0])]
        if extent:
            # Fit the model *inside* the recognised box on all three axes.
            # Scaling by height alone made wide models poke through: a house
            # 1.9 wide x 1.15 tall scaled to 8 m tall renders 13 m across,
            # 3 m wider than the box the camera actually saw, and it reached
            # into the carriageway.
            scale = min(size[0] / extent[0], size[1] / extent[2],
                        size[2] / extent[1])
        else:
            scale = float(block.get("scale", 1.0))
        props.append({
            "kind": str(block.get("kind", "block")),
            "model": model,
            "id": index,
            "x": block.get("x"),
            "y": block.get("y"),
            "z": 0.0,
            "yaw": block.get("yaw"),
            "scale": round(scale, 4),
            "side": 0,
        })
    return props


def _prop_footprint(prop: dict, samples: int = 5) -> list[tuple[float, float]]:
    """World ground-plane samples covering a prop's base (metres)."""
    x = float(prop.get("x") or 0.0)
    y = float(prop.get("y") or 0.0)
    extent = _model_extent(str(prop.get("model", "")))
    scale = float(prop.get("scale", 1.0))
    if extent:
        width = extent[0] * scale
        depth = extent[2] * scale
    else:
        width = depth = 1.0
    if prop.get("kind") != "building":
        # A lamp/tree is a thin post: its base is a point, not a box.
        width = depth = min(max(width, depth), 0.6)
    yaw = float(prop.get("yaw") or 0.0)
    ca, sa = math.cos(yaw), math.sin(yaw)
    pts: list[tuple[float, float]] = []
    for i in range(samples):
        u = (i / (samples - 1) - 0.5) * width
        for j in range(samples):
            v = (j / (samples - 1) - 0.5) * depth
            pts.append((x + u * ca - v * sa, y + u * sa + v * ca))
    return pts


def props_clear_of_road(props: list[dict],
                        segments: list[list[list[float]]],
                        margin: float = 0.35) -> tuple[list[dict], list[dict]]:
    """Split props into (kept, dropped) so none is drawn on the road surface.

    The road surface is swept ``ROAD_PROFILE`` along ``segments``; a prop whose
    base falls on the carriageway would sit in the traffic lane. Props come
    from ground-truth block coordinates while the road comes from perception,
    so a lane-keeping error can shift the road under a correctly placed
    building. The invariant wins: scenery is never painted onto the asphalt.
    A lamp on the verge or pavement is where it belongs and is kept.
    """
    asphalt = [o for o, _z, k in ROAD_PROFILE if k in ("asphalt", "marking")]
    lo, hi = min(asphalt) - margin, max(asphalt) + margin
    centre = [(p[0], p[1], p[2]) for seg in segments for p in seg]
    kept: list[dict] = []
    dropped: list[dict] = []
    if not centre:
        return props, dropped
    for prop in props:
        on_road = False
        for sx, sy in _prop_footprint(prop):
            # Nearest centreline vertex; segments are ~0.5 m apart.
            best = None
            for c in centre:
                d2 = (c[0] - sx) ** 2 + (c[1] - sy) ** 2
                if best is None or d2 < best[0]:
                    best = (d2, c)
            _d2, c = best
            along = ((sx - c[0]) * math.cos(c[2])
                     + (sy - c[1]) * math.sin(c[2]))
            if abs(along) > 0.8:
                continue
            offset = ((sx - c[0]) * -math.sin(c[2])
                      + (sy - c[1]) * math.cos(c[2]))
            if lo <= offset <= hi:
                on_road = True
                break
        (dropped if on_road else kept).append(prop)
    return kept, dropped


def copy_prop_models(props: list[dict], out_dir: Path) -> int:
    """Copy the glb files used by the props (and the ego) into the run dir.

    assets/ sits outside viewer_three/, so a static server rooted there cannot
    reach it. Copying keeps every exported run self-contained (same idea as the
    JPEG frames), at ~40 KB per model.
    """
    src_root = ROOT / "assets" / "kit-cidade-lowpoly" / "models"
    if not src_root.is_dir():
        return 0
    copied = 0
    models = {p["model"] for p in props} | {EGO_MODEL}
    for model in sorted(models):
        src = src_root / f"{model}.glb"
        if not src.is_file():
            continue
        dst = out_dir / "models" / f"{model}.glb"
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        copied += 1
    return copied


def write_index(out_root: Path, preferred: str | None = None) -> None:
    """Register exported runs so the viewer can open without ?scene=.

    ``preferred`` (the run just exported) is listed first: opening the bare
    viewer then shows the run the player picked, not whichever run happens to
    have the newest timestamp.
    """
    runs = sorted(out_root.glob("run_*"), reverse=True)
    if preferred:
        runs.sort(key=lambda path: path.name != preferred)
    entries = []
    for run_dir in runs:
        scene_path = run_dir / "scene.json"
        if not scene_path.is_file():
            continue
        try:
            meta = json.loads(scene_path.read_text(encoding="utf-8")).get("meta", {})
        except (OSError, json.JSONDecodeError):
            continue
        entries.append({
            "run": run_dir.name,
            "scene": f"{run_dir.name}/scene.json",
            "world": meta.get("world"),
            "frames": meta.get("frames"),
            "road_source": meta.get("road_source"),
        })
    if not entries:
        return
    (out_root / "index.json").write_text(
        json.dumps({"runs": entries}, indent=1), encoding="utf-8")


def export(run_dir: Path, out_dir: Path, stride: int = 1,
           spacing: float = 1.0, road: str = "sensor",
           score: bool = False) -> dict:
    records = read_trace(run_dir)
    if not records:
        raise SystemExit(f"no usable trace records in {run_dir}")
    run_meta = read_run_meta(run_dir)
    frames = frame_files(run_dir)
    overlays = overlay_files(run_dir)
    overlay_keys = sorted(overlays)
    surrounds = surround_files(run_dir)
    surround_keys = sorted(surrounds)
    fusion = RadarFusion(load_radar_config())
    lane_width = load_lane_width()
    lane_reference = load_lane_reference()
    if road not in ("sensor", "map"):
        raise SystemExit(f"unknown road mode: {road}")
    # The map centreline is only built in map mode: sensor mode must not read
    # track.json at all, or the whole point of the mode is lost.
    centerline = Centerline(spacing) if road == "map" else None
    traced = TracedRoad(lane_reference, lane_width=lane_width) if road == "sensor" else None

    def object_yaw(wx: float, wy: float, ego_yaw: float, lane_model: dict) -> float:
        """Box heading: map centreline in map mode, ego lane model otherwise."""
        if centerline is not None:
            return centerline.nearest_yaw(wx, wy)
        return ego_yaw + float(lane_model.get("psi", 0.0))

    out_dir.mkdir(parents=True, exist_ok=True)
    out_frames = out_dir / "frames"
    out_frames.mkdir(parents=True, exist_ok=True)
    out_bev = out_dir / "bev"
    out_bev.mkdir(parents=True, exist_ok=True)
    out_surround = out_dir / "surround"
    out_surround.mkdir(parents=True, exist_ok=True)

    scene_frames: list[dict] = []
    path: list[list[float]] = []
    copied: set[int] = set()
    copied_bev: set[int] = set()
    copied_surround: set[int] = set()
    radar_points = 0
    for index, record in enumerate(records):
        if stride > 1 and index % stride != 0:
            continue
        gps = record.get("gps") or [0.0, 0.0, 0.0]
        ex, ey = float(gps[0]), float(gps[1])
        yaw = float(record.get("yaw") or 0.0)
        seq = int(record.get("seq", index + 1))
        debug = (record.get("control") or {}).get("debug") or {}
        ego_lane = debug.get("ego_lane") or {}
        lane = {
            "valid": bool(ego_lane.get("valid", False)),
            "e": round(float(ego_lane.get("e", debug.get("e", 0.0))), 4),
            "psi": round(float(ego_lane.get("psi", debug.get("psi", 0.0))), 4),
            "kappa": round(float(debug.get("kappa", 0.0)), 5),
            "confidence": round(float(ego_lane.get(
                "confidence", debug.get("confidence", 0.0))), 3),
            # Which lane the observer was in, read from the yellow centre line.
            "markings": (debug.get("lane") or {}).get("markings"),
        }
        if "lane_index" in ego_lane:
            lane["lane_index"] = int(ego_lane["lane_index"])
        path.append([round(ex, 3), round(ey, 3), 0.03])
        if traced is not None:
            traced.add(ex, ey, yaw, lane)

        radar = []
        for target in parse_targets(record.get("radar_raw"), fusion.max_targets):
            forward, lateral = fusion.to_ego(target)
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            radar.append({
                "x": round(wx, 3), "y": round(wy, 3), "z": 0.55,
                "rate": round(float(target.speed), 3),
                "range": round(float(target.distance), 3),
            })
        radar_points += len(radar)

        objects = []
        for item in debug.get("obstacles") or []:
            if not isinstance(item, dict):
                continue
            forward = float(item.get("forward", 0.0))
            lateral = float(item.get("lateral", 0.0))
            width = float(item.get("width", 0.0))
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            length, height = box_dims(str(item.get("kind", "")), width)
            objects.append({
                "kind": str(item.get("kind", "unknown")),
                "x": round(wx, 3), "y": round(wy, 3),
                "yaw": round(object_yaw(wx, wy, yaw, lane), 4),
                "w": round(width, 3), "len": round(length, 3),
                "h": round(height, 3),
                "conf": round(float(item.get("confidence", 0.0)), 3),
            })

        tracks = []
        for item in debug.get("tracks") or []:
            if not isinstance(item, dict):
                continue
            if float(item.get("missed_s", 0.0)) > 0.5:
                continue
            forward = float(item.get("forward", 0.0))
            lateral = float(item.get("lateral", 0.0))
            width = float(item.get("width", 0.0))
            wx, wy = to_world(ex, ey, yaw, forward, lateral)
            length, height = box_dims(str(item.get("kind", "")), width)
            tracks.append({
                "id": int(item.get("id", -1)),
                "kind": str(item.get("kind", "unknown")),
                "source": str(item.get("source", "mono")),
                "x": round(wx, 3), "y": round(wy, 3),
                "yaw": round(object_yaw(wx, wy, yaw, lane), 4),
                "w": round(width, 3), "len": round(length, 3),
                "h": round(height, 3),
                "rate": round(float(item.get("range_rate", 0.0)), 3),
                "sigma": item.get("sigma_rate"),
            })

        camera = None
        if seq in frames:
            name = f"{seq:06d}.jpg"
            camera = f"frames/{name}"
            if seq not in copied:
                shutil.copy2(frames[seq], out_frames / name)
                copied.add(seq)

        bev = None
        if overlay_keys:
            k = bisect.bisect_right(overlay_keys, seq) - 1
            if k >= 0:
                oseq = overlay_keys[k]
                name = f"{oseq:06d}.jpg"
                bev = f"bev/{name}"
                if oseq not in copied_bev:
                    shutil.copy2(overlays[oseq], out_bev / name)
                    copied_bev.add(oseq)

        surround = None
        if surround_keys:
            k = bisect.bisect_right(surround_keys, seq) - 1
            if k >= 0:
                oseq = surround_keys[k]
                name = f"{oseq:06d}.jpg"
                surround = f"surround/{name}"
                if oseq not in copied_surround:
                    shutil.copy2(surrounds[oseq], out_surround / name)
                    copied_surround.add(oseq)

        following = debug.get("following") or {}
        radar_debug = debug.get("radar") or {}
        control = record.get("control") or {}
        hud = {
            "mode": str(control.get("mode", "")),
            "v": round(float(record.get("client_v", 0.0)), 3),
            "target": debug.get("target"),
            "gap": following.get("gap"),
            "ttc": radar_debug.get("ttc_s"),
        }

        scene_frames.append({
            "t": round(float(record.get("sim_time", 0.0)), 3),
            "seq": seq,
            "ego": {
                "x": round(ex, 3), "y": round(ey, 3), "z": 0.4,
                "yaw": round(yaw, 5),
                "v": round(float(record.get("client_v", 0.0)), 3),
            },
            "camera": camera,
            "bev": bev,
            "surround": surround,
            "lane": lane,
            "radar": radar,
            "objects": objects,
            "tracks": tracks,
            "hud": hud,
        })

    prop_models = 0
    props_source = "none"
    static: dict = {"path": path, "road_source": road}
    if centerline is not None:
        static.update({
            "centerline": centerline.points(),
            "road_left": centerline.left,
            "road_right": centerline.right,
            "shoulder_left": centerline.shoulder_left,
            "shoulder_right": centerline.shoulder_right,
        })
    if traced is not None:
        segments = traced.segments(path)
        static["traced"] = {
            "cell_m": traced.cell,
            "s_max_m": traced.s_max,
            "cells": traced.cells(),
            "segments": segments,
        }
        blocks = load_scenery_blocks()
        seen = seen_block_ids(records)
        props = props_from_blocks(blocks, seen)
        # No recognitions means an older trace (or a camera without a
        # Recognition node). Fall back to the synthetic layout so the viewer is
        # still usable, but say so: this path draws scenery nobody perceived.
        props_source = "sensor" if props else "synthetic"
        if not props:
            props = place_props(segments)
        # Ground-truth block positions and a perception-driven road can
        # disagree (e.g. the car drifts a lane on a curve). Never let a prop
        # land on the swept road: drop the ones that do.
        props, props_dropped = props_clear_of_road(props, segments)
        static["props"] = props
        static["props_dropped"] = len(props_dropped)
        static["blocks_seen"] = len(seen)
        static["blocks_total"] = len(blocks)
        static["road"] = {"profile": [[o, z, k] for o, z, k in ROAD_PROFILE]}

    prop_models = copy_prop_models(static.get("props", []) or [], out_dir)

    scene = {
        "version": 1,
        "meta": {
            "run": run_dir.name,
            "world": str(run_meta.get("world") or ""),
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "source": "control.jsonl (offline)",
            "coordinate": ("webots-world: X/Y ground plane, Z up, "
                           "yaw about +Z from +X toward +Y"),
            "pose": "simulation localization (gps/yaw); render scaffold only",
            "road_source": road,
            "props_source": props_source,
            "truth_fed_back": False,
            "lane_width_m": lane_width,
            "lane_reference_m": lane_reference,
            "ego_model": EGO_MODEL,
            "ego_length_m": EGO_LENGTH_M,
            "sample_stride": stride,
            "frames": len(scene_frames),
            "sensors": load_sensor_meta(),
        },
        "static": static,
        "frames": scene_frames,
    }

    scene_path = out_dir / "scene.json"
    scene_path.write_text(json.dumps(scene, separators=(",", ":")),
                          encoding="utf-8")
    write_index(out_dir.parent, preferred=out_dir.name)
    summary = {
        "scene": str(scene_path),
        "frames": len(scene_frames),
        "images": len(copied),
        "bev_images": len(copied_bev),
        "surround_images": len(copied_surround),
        "radar_points": radar_points,
        "road_source": road,
        "road_cells": len(static.get("traced", {}).get("cells", []))
        if traced is not None else len(static.get("centerline", [])),
        "props": len(static.get("props", [])),
        "prop_models": prop_models,
        "size_mb": round(scene_path.stat().st_size / 1e6, 2),
    }
    if score and traced is not None:
        summary["score"] = traced.score()
    return summary


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export a run to the neutral SR scene stream")
    parser.add_argument("--run", required=True, help="server/artifacts/run_*")
    parser.add_argument("--out", type=Path, default=None,
                        help="output dir (default viewer_three/data/<run>)")
    parser.add_argument("--stride", type=int, default=1,
                        help="keep every Nth trace frame")
    parser.add_argument("--spacing", type=float, default=1.0,
                        help="centreline sample spacing [m]")
    parser.add_argument("--road", choices=("sensor", "map"), default="sensor",
                        help="sensor: rebuild the road from perception only "
                             "(default); map: draw track.json as a reference")
    parser.add_argument("--score", action="store_true",
                        help="after exporting, report traced road error against "
                             "track.json (evaluation only; never stored)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    run_dir = Path(args.run)
    if not (run_dir / "control.jsonl").exists():
        raise SystemExit(f"missing control.jsonl in {run_dir}")
    out_dir = args.out or (DEFAULT_OUT / run_dir.name)
    summary = export(run_dir, out_dir, max(1, args.stride),
                     max(0.25, args.spacing), args.road, args.score)
    print(json.dumps(summary, indent=2))
    print(f"serve: python3 -m http.server -d {ROOT / 'viewer_three'} 8000")
    try:
        rel = out_dir.resolve().relative_to((ROOT / "viewer_three").resolve())
        print(f"open:  http://localhost:8000/?scene={rel.as_posix()}/scene.json")
    except ValueError:
        print(f"scene: {out_dir / 'scene.json'} (outside viewer_three)")


if __name__ == "__main__":
    main()
