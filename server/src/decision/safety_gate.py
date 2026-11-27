"""Timer-based longitudinal safety gates for the auto pipeline.

Each gate latches a triggering condition and only stops after it has persisted
for a configured window. This module owns those timers so the pipeline body
stays an orchestrator. The checks mirror the previous inline logic exactly
(same thresholds, same order, same debug keys); the pipeline still builds the
``Control`` and the debug dict, this module only reports a verdict.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class GateResult:
    stop: bool = False
    reason: str | None = None
    # Debug flags mirroring the old inline ``debug[...] = True`` entries.
    stale: bool = False
    overspeed: bool = False
    drift: bool = False
    degraded: bool = False


class SafetyGate:
    def __init__(self, cfg: dict | None = None) -> None:
        cfg = cfg or {}
        self.stale_frame_s = float(cfg.get("stale_frame_s", 0.5))
        self.overspeed_margin = float(cfg.get("overspeed_margin_mps", 2.0))
        self.overspeed_hold_s = float(cfg.get("overspeed_hold_s", 1.0))
        self.max_heading = float(cfg.get("max_heading_rad", 0.9))
        self.drift_hold_s = float(cfg.get("drift_hold_s", 0.5))
        self.stop_confidence = float(cfg.get("stop_confidence", 0.12))
        self.stop_hold_s = float(cfg.get("stop_hold_s", 0.6))
        self.reset()

    def reset(self) -> None:
        self._stale_since: float | None = None
        self._last_sig: int | None = None
        self._overspeed_since: float | None = None
        self._drift_since: float | None = None
        self._low_conf_since: float | None = None

    @staticmethod
    def frame_signature(frame) -> int:
        return hash(frame[::16, ::16].tobytes())

    def check_stale(self, sig: int, now: float) -> GateResult:
        stale = False
        if sig == self._last_sig:
            if self._stale_since is None:
                self._stale_since = now
            if now - self._stale_since >= self.stale_frame_s:
                return GateResult(stop=True, reason="stale_frame")
            stale = True
        else:
            self._stale_since = None
        self._last_sig = sig
        return GateResult(stale=stale)

    def check_overspeed(self, v: float, max_speed: float,
                        now: float) -> GateResult:
        if v > max_speed + self.overspeed_margin:
            if self._overspeed_since is None:
                self._overspeed_since = now
            if now - self._overspeed_since >= self.overspeed_hold_s:
                return GateResult(stop=True, reason="overspeed")
            return GateResult(overspeed=True)
        self._overspeed_since = None
        return GateResult()

    def check_drift(self, psi: float, now: float) -> GateResult:
        drift = abs(psi) > self.max_heading
        if drift:
            if self._drift_since is None:
                self._drift_since = now
            if now - self._drift_since >= self.drift_hold_s:
                return GateResult(stop=True, reason="lane_geometry", drift=True)
            return GateResult(drift=True)
        self._drift_since = None
        return GateResult()

    def check_low_confidence(self, confidence: float,
                             now: float) -> GateResult:
        if confidence < self.stop_confidence:
            if self._low_conf_since is None:
                self._low_conf_since = now
            if now - self._low_conf_since >= self.stop_hold_s:
                return GateResult(stop=True, reason="low_confidence",
                                  degraded=True)
            return GateResult(degraded=True)
        self._low_conf_since = None
        return GateResult()


__all__ = ["GateResult", "SafetyGate"]
