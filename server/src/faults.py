"""Deterministic sensor-fault injection for M2 robustness tests.

Applied to the decoded camera frame before perception. Modes:
    none | blur | noise | darken | occlude | black | missing | freeze

``missing`` drops (returns None) every ``period``-th active frame; ``freeze``
holds the last pre-fault frame. The schedule is based on simulation time.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from common.safety import clamp

MODES = ("none", "blur", "noise", "darken", "occlude", "black", "missing", "freeze")


@dataclass
class FaultConfig:
    mode: str = "none"
    start_s: float = 0.0
    duration_s: float = 0.0  # 0 = until the run ends
    severity: float = 0.5
    side: str = "right"
    period: int = 30
    seed: int = 7

    @classmethod
    def from_dict(cls, config: dict | None) -> "FaultConfig":
        config = config or {}
        mode = str(config.get("mode", "none"))
        if mode not in MODES:
            mode = "none"
        side = str(config.get("side", "right"))
        return cls(
            mode=mode,
            start_s=float(config.get("start_s", 0.0)),
            duration_s=float(config.get("duration_s", 0.0)),
            severity=clamp(float(config.get("severity", 0.5)), 0.0, 1.0),
            side=side if side in ("left", "right") else "right",
            period=max(1, int(config.get("period", 30))),
            seed=int(config.get("seed", 7)),
        )


class FaultInjector:
    def __init__(self, config: dict | FaultConfig | None = None) -> None:
        self.config = config if isinstance(config, FaultConfig) else FaultConfig.from_dict(config)
        self._rng = np.random.default_rng(self.config.seed)
        self._last_good: np.ndarray | None = None
        self._active_frames = 0
        self.applied = 0

    def active(self, sim_time: float) -> bool:
        cfg = self.config
        if cfg.mode == "none":
            return False
        end = cfg.start_s + cfg.duration_s if cfg.duration_s > 0 else float("inf")
        return cfg.start_s <= sim_time < end

    def mode_at(self, sim_time: float) -> str | None:
        return self.config.mode if self.active(sim_time) else None

    def describe(self) -> str:
        cfg = self.config
        return (f"mode={cfg.mode} start={cfg.start_s:.1f}s duration={cfg.duration_s:.1f}s "
                f"severity={cfg.severity:.2f} side={cfg.side} period={cfg.period}")

    def apply(self, frame: np.ndarray | None, sim_time: float,
              seq: int = 0) -> np.ndarray | None:
        if frame is None:
            return None
        mode = self.mode_at(sim_time)
        if mode is None:
            self._last_good = frame
            self._active_frames = 0
            return frame
        self._active_frames += 1
        self.applied += 1
        if self._last_good is None:
            self._last_good = frame
        cfg = self.config

        if mode == "blur":
            size = 3 + 2 * int(round(cfg.severity * 5.0))
            return cv2.GaussianBlur(frame, (size, size), 0)
        if mode == "noise":
            sigma = 60.0 * cfg.severity
            noise = self._rng.normal(0.0, sigma, frame.shape)
            return np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        if mode == "darken":
            factor = clamp(1.0 - 0.9 * cfg.severity, 0.05, 1.0)
            return (frame.astype(np.float32) * factor).astype(np.uint8)
        if mode == "occlude":
            out = frame.copy()
            width = out.shape[1]
            cut = int(round(width * cfg.severity))
            if cfg.side == "left":
                out[:, :cut] = 0
            else:
                out[:, width - cut:] = 0
            return out
        if mode == "black":
            return np.zeros_like(frame)
        if mode == "missing":
            if self._active_frames % cfg.period == 0:
                return None
            return frame
        if mode == "freeze":
            return self._last_good.copy()
        return frame
