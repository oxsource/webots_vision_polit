"""Per-run logging: JSONL control trace, previews, overlays, summary metrics."""

from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np

from pipeline import Control


class RunLogger:
    def __init__(self, artifacts_dir: Path, run_id: str, evaluator=None) -> None:
        self.run_dir = artifacts_dir / f"run_{run_id}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._trace_path = self.run_dir / "control.jsonl"
        self._trace = self._trace_path.open("w", encoding="utf-8")
        self._evaluator = evaluator
        self._latencies: list[float] = []
        self._confidences: list[float] = []
        self._modes: dict[str, int] = {}
        self._faults: dict[str, int] = {}
        self._overlay_dir: Path | None = None
        self._frame_dir: Path | None = None
        self._saved_frames = 0
        self._frames = 0
        self._start = time.monotonic()
        self._first_frame_ts: float | None = None
        self._last_frame_ts: float | None = None
        self._preview_warned = False
        print(f"[logger] run directory: {self.run_dir}", flush=True)

    def log(self, seq: int, header: dict, control: Control, latency_ms: float,
            jpeg_bytes: int, gt: dict | None = None,
            fault: str | None = None) -> None:
        now = time.monotonic()
        if self._first_frame_ts is None:
            self._first_frame_ts = now
        self._last_frame_ts = now
        self._latencies.append(latency_ms)
        self._confidences.append(float(control.confidence))
        self._modes[control.mode] = self._modes.get(control.mode, 0) + 1
        if fault:
            self._faults[fault] = self._faults.get(fault, 0) + 1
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
            "gt": gt,
            "fault": fault,
            "control": control.to_header(),
        }
        self._trace.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._trace.flush()

    def save_preview(self, frame: np.ndarray | None, seq: int, every: int = 5) -> None:
        if frame is None or every <= 0 or seq % every != 0:
            return
        path = self.run_dir / "latest.jpg"
        ok = cv2.imwrite(str(path), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok and not self._preview_warned:
            print(f"[logger] failed to write preview to {path}", flush=True)
            self._preview_warned = True

    def save_frame_jpeg(self, payload: bytes, seq: int, every: int = 20,
                        max_frames: int = 0) -> None:
        """Store the original client JPEG so offline replay decodes identical pixels."""
        if (not payload or seq % max(1, every) != 0
                or (max_frames > 0 and self._saved_frames >= max_frames)):
            return
        if self._frame_dir is None:
            self._frame_dir = self.run_dir / "frames"
            self._frame_dir.mkdir(exist_ok=True)
        (self._frame_dir / f"{seq:06d}.jpg").write_bytes(payload)
        self._saved_frames += 1

    def save_overlay(self, vis: np.ndarray | None, seq: int, every: int = 10) -> None:
        if vis is None or seq % max(1, every) != 0:
            return
        if self._overlay_dir is None:
            self._overlay_dir = self.run_dir / "overlays"
            self._overlay_dir.mkdir(exist_ok=True)
        cv2.imwrite(str(self._overlay_dir / f"{seq:06d}.jpg"), vis,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 88])

    def close(self) -> None:
        duration = max(time.monotonic() - self._start, 1e-9)
        if self._first_frame_ts is not None and self._last_frame_ts is not None:
            active = max(self._last_frame_ts - self._first_frame_ts, 1e-9)
            active_fps = (self._frames - 1) / active if self._frames > 1 else 0.0
        else:
            active = 0.0
            active_fps = 0.0
        latencies = np.asarray(self._latencies, dtype=np.float64)
        confidences = np.asarray(self._confidences, dtype=np.float64)
        metrics = {
            "frames": self._frames,
            "duration_s": round(duration, 3),
            "active_duration_s": round(active, 3),
            "fps_active": round(active_fps, 3),
            "modes": self._modes,
            "faults": self._faults,
            "confidence_mean": round(float(confidences.mean()), 4) if confidences.size else None,
            "confidence_p05": round(float(np.percentile(confidences, 5)), 4)
            if confidences.size else None,
            "server_latency_p50_ms": round(float(np.percentile(latencies, 50)), 3) if latencies.size else None,
            "server_latency_p95_ms": round(float(np.percentile(latencies, 95)), 3) if latencies.size else None,
        }
        if self._evaluator is not None:
            metrics["ground_truth"] = self._evaluator.summary()
        (self.run_dir / "metrics.json").write_text(
            json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
        self._trace.close()
        print(f"[logger] closed {self._trace_path} ({self._frames} frames)", flush=True)
