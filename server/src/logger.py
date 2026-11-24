"""Per-run logging: JSONL control trace, latest preview JPEG, summary metrics."""

from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np

from pipeline import Control


class RunLogger:
    def __init__(self, artifacts_dir: Path, run_id: str) -> None:
        self.run_dir = artifacts_dir / f"run_{run_id}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._trace_path = self.run_dir / "control.jsonl"
        self._trace = self._trace_path.open("w", encoding="utf-8")
        self._latencies: list[float] = []
        self._frames = 0
        self._start = time.monotonic()
        self._first_frame_ts: float | None = None
        self._last_frame_ts: float | None = None
        self._preview_warned = False
        print(f"[logger] run directory: {self.run_dir}", flush=True)

    def log(self, seq: int, header: dict, control: Control, latency_ms: float,
            jpeg_bytes: int) -> None:
        now = time.monotonic()
        if self._first_frame_ts is None:
            self._first_frame_ts = now
        self._last_frame_ts = now
        self._latencies.append(latency_ms)
        self._frames += 1
        record = {
            "seq": seq,
            "sim_time": header.get("sim_time"),
            "client_v": header.get("v"),
            "client_steer": header.get("steer"),
            "steer_measured": header.get("steer_measured"),
            "yaw": header.get("yaw"),
            "yaw_rate": header.get("yaw_rate"),
            "gps": header.get("gps"),
            "jpeg_bytes": jpeg_bytes,
            "server_latency_ms": round(latency_ms, 3),
            "control": control.to_header(),
        }
        self._trace.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._trace.flush()

    def save_preview(self, frame: np.ndarray | None, seq: int, every: int = 5) -> None:
        if frame is None or seq % max(1, every) != 0:
            return
        path = self.run_dir / "latest.jpg"
        ok = cv2.imwrite(str(path), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok and not self._preview_warned:
            print(f"[logger] failed to write preview to {path}", flush=True)
            self._preview_warned = True

    def close(self) -> None:
        duration = max(time.monotonic() - self._start, 1e-9)
        if self._first_frame_ts is not None and self._last_frame_ts is not None:
            active = max(self._last_frame_ts - self._first_frame_ts, 1e-9)
            active_fps = (self._frames - 1) / active if self._frames > 1 else 0.0
        else:
            active = 0.0
            active_fps = 0.0
        latencies = np.asarray(self._latencies, dtype=np.float64)
        metrics = {
            "frames": self._frames,
            "duration_s": round(duration, 3),
            "active_duration_s": round(active, 3),
            "fps_active": round(active_fps, 3),
            "server_latency_p50_ms": round(float(np.percentile(latencies, 50)), 3) if latencies.size else None,
            "server_latency_p95_ms": round(float(np.percentile(latencies, 95)), 3) if latencies.size else None,
        }
        (self.run_dir / "metrics.json").write_text(
            json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
        self._trace.close()
        print(f"[logger] closed {self._trace_path} ({self._frames} frames)", flush=True)
