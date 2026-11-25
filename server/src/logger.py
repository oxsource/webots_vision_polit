"""Per-run logging: JSONL control trace, previews, overlays, summary metrics."""

from __future__ import annotations

import json
import queue
import threading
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
        self._obstacle_counts: dict[str, int] = {}
        self._obstacle_frames = 0
        self._obstacle_stop_frames = 0
        self._obstacle_min_forward: float | None = None
        self._overlay_dir: Path | None = None
        self._frame_dir: Path | None = None
        self._saved_frames = 0
        self._frames = 0
        self._start = time.monotonic()
        self._first_frame_ts: float | None = None
        self._last_frame_ts: float | None = None
        self._preview_warned = False
        self._trace_queue: queue.Queue = queue.Queue()
        self._media_queue: queue.Queue = queue.Queue(maxsize=32)
        self._dropped_media = 0
        self._trace_worker = threading.Thread(
            target=self._write_trace_worker, name="run-trace-writer", daemon=True)
        self._media_worker = threading.Thread(
            target=self._write_media_worker, name="run-media-writer", daemon=True)
        self._trace_worker.start()
        self._media_worker.start()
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
        obstacles = control.debug.get("obstacles") or []
        if obstacles:
            self._obstacle_frames += 1
            for obstacle in obstacles:
                kind = str(obstacle.get("kind", "unknown"))
                self._obstacle_counts[kind] = self._obstacle_counts.get(kind, 0) + 1
                forward = obstacle.get("forward")
                if forward is not None:
                    value = float(forward)
                    if self._obstacle_min_forward is None or value < self._obstacle_min_forward:
                        self._obstacle_min_forward = value
        if control.debug.get("reason") == "obstacle_stop":
            self._obstacle_stop_frames += 1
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
        self._trace_queue.put(json.dumps(record, ensure_ascii=False) + "\n")

    def save_preview(self, frame: np.ndarray | None, seq: int, every: int = 5) -> None:
        if frame is None or every <= 0 or seq % every != 0:
            return
        self._enqueue_media(("preview", frame.copy()))

    def save_frame_jpeg(self, payload: bytes, seq: int, every: int = 20,
                        max_frames: int = 0) -> None:
        """Store the original client JPEG so offline replay decodes identical pixels."""
        if (not payload or seq % max(1, every) != 0
                or (max_frames > 0 and self._saved_frames >= max_frames)):
            return
        if self._frame_dir is None:
            self._frame_dir = self.run_dir / "frames"
            self._frame_dir.mkdir(exist_ok=True)
        self._enqueue_media(("frame", self._frame_dir / f"{seq:06d}.jpg", payload))
        self._saved_frames += 1

    def save_overlay(self, vis: np.ndarray | None, seq: int, every: int = 10) -> None:
        if vis is None or seq % max(1, every) != 0:
            return
        if self._overlay_dir is None:
            self._overlay_dir = self.run_dir / "overlays"
            self._overlay_dir.mkdir(exist_ok=True)
        self._enqueue_media(("overlay", self._overlay_dir / f"{seq:06d}.jpg", vis.copy()))

    def _enqueue_media(self, item: tuple) -> None:
        try:
            self._media_queue.put_nowait(item)
        except queue.Full:
            self._dropped_media += 1

    def _write_trace_worker(self) -> None:
        pending = 0
        while True:
            line = self._trace_queue.get()
            if line is None:
                self._trace.flush()
                self._trace_queue.task_done()
                return
            self._trace.write(line)
            pending += 1
            if pending >= 20:
                self._trace.flush()
                pending = 0
            self._trace_queue.task_done()

    def _write_media_worker(self) -> None:
        while True:
            item = self._media_queue.get()
            if item is None:
                self._media_queue.task_done()
                return
            kind = item[0]
            try:
                if kind == "preview":
                    path = self.run_dir / "latest.jpg"
                    ok = cv2.imwrite(str(path), item[1],
                                     [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                    if not ok and not self._preview_warned:
                        print(f"[logger] failed to write preview to {path}", flush=True)
                        self._preview_warned = True
                elif kind == "frame":
                    item[1].write_bytes(item[2])
                elif kind == "overlay":
                    cv2.imwrite(str(item[1]), item[2],
                                [int(cv2.IMWRITE_JPEG_QUALITY), 88])
            except Exception as exc:
                print(f"[logger] media write failed ({kind}): {exc}", flush=True)
            finally:
                self._media_queue.task_done()

    def close(self) -> None:
        self._trace_queue.put(None)
        self._media_queue.put(None)
        self._trace_worker.join()
        self._media_worker.join()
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
            "media_dropped": self._dropped_media,
            "obstacles": {
                "frames": self._obstacle_frames,
                "stop_frames": self._obstacle_stop_frames,
                "counts": self._obstacle_counts,
                "min_forward_m": round(self._obstacle_min_forward, 3)
                if self._obstacle_min_forward is not None else None,
            },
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
