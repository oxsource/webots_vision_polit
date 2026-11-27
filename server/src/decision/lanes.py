"""Lane arbitration: which lane model drives control, and when one is lost.

Perception detects the ego lane and, during an avoidance lane change, the
adjacent target lane. This module picks the lane model used by control (the
avoidance offset is expressed in the ego-lane frame, so lane and path offset
must be selected together), owns the post-manoeuvre handover window back to
the ego detector, and reports a lost lane so the pipeline can stop.

It reads no images and builds no ``Control``; it only holds the arbitration
state between frames. Camera-side re-seeding of the target detector stays in
the pipeline, which calls :meth:`on_avoidance` before re-detecting.
"""

from __future__ import annotations

from dataclasses import dataclass

from perception.lanes import LaneObservation


@dataclass
class LaneDecision:
    lane: LaneObservation
    path_offset: float = 0.0
    reason: str | None = None
    confidence: float | None = None
    handover: bool = False


class LaneManager:
    def __init__(self, config: dict | None = None,
                 stop_confidence: float = 0.12) -> None:
        cfg = config or {}
        self.handover_e_max = float(cfg.get("handover_e_max_m", 0.8))
        self.handover_psi_max = float(cfg.get("handover_psi_max_rad", 0.25))
        self.handover_frames = max(1, int(cfg.get("handover_frames", 5)))
        self.stop_confidence = float(stop_confidence)
        self.reset()

    def reset(self) -> None:
        self._was_active = False
        self._handover = False
        self._good = 0

    @property
    def handover(self) -> bool:
        return self._handover

    def on_avoidance(self, active: bool) -> tuple[bool, bool]:
        """Track avoidance start/end; returns ``(started, ended)``.

        ``started`` lets the pipeline re-seed and re-detect the target lane
        before calling :meth:`select`; ``ended`` opens the handover window.
        """
        started = active and not self._was_active
        ended = self._was_active and not active
        self._was_active = active
        if ended:
            self._handover = True
            self._good = 0
        return started, ended

    def select(self, obs: LaneObservation,
               target_obs: LaneObservation | None, active: bool,
               offset: float, lane_width: float) -> LaneDecision:
        # Count how long the ego detector has re-acquired the original lane
        # before handing control back from the target lane.
        handover = False
        if not active and self._handover:
            if (obs.valid
                    and abs(obs.e) <= self.handover_e_max
                    and abs(obs.psi) <= self.handover_psi_max
                    and obs.confidence >= self.stop_confidence):
                self._good += 1
            else:
                self._good = 0
            if self._good >= self.handover_frames:
                self._handover = False
            handover = self._handover

        if active:
            if target_obs is None or not target_obs.valid:
                return LaneDecision(
                    lane=obs, reason="target_lane_lost",
                    confidence=target_obs.confidence if target_obs else 0.0,
                    handover=handover)
            return LaneDecision(lane=target_obs,
                                path_offset=offset - lane_width,
                                handover=handover)
        if self._handover:
            if target_obs is not None and target_obs.valid:
                return LaneDecision(lane=target_obs,
                                    path_offset=-lane_width, handover=True)
            if obs.valid:
                self._handover = False
                return LaneDecision(lane=obs, handover=handover)
            return LaneDecision(lane=obs, reason="lane_lost",
                                confidence=obs.confidence,
                                handover=handover)
        if not obs.valid:
            return LaneDecision(lane=obs, reason="lane_lost",
                                confidence=obs.confidence)
        return LaneDecision(lane=obs, confidence=obs.confidence)


__all__ = ["LaneDecision", "LaneManager"]
