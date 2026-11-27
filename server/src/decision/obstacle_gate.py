"""E3.1 static-obstacle stop/slow gate with a latched stop.

``nearest_in_path`` (perception) picks the object on the driven path; this
module turns its distance into a stop or a speed cap, and keeps the stop
latched after the object drops out of the frame. The latch survives safety
stops on purpose (a phantom resume against a still-present blocker is worse
than a stale stop) and is cleared only by a full ``reset()``.

Detection stays in ``perception.obstacles``; only the stop/slow policy and
its state live here. The pipeline still builds ``Control``.
"""

from __future__ import annotations

from dataclasses import dataclass

from perception.lanes import LaneObservation
from perception.obstacles import (ObstacleObservation, nearest_in_path,
                                  obstacle_speed_limit)


@dataclass
class ObstacleGateOutput:
    stop: bool = False
    cap: float | None = None
    obstacle: ObstacleObservation | None = None
    latched: bool = False


class StaticObstacleGate:
    def __init__(self, config: dict | None = None) -> None:
        cfg = config or {}
        self.stop_distance = float(cfg.get("stop_distance_m", 6.0))
        self.slow_distance = float(cfg.get("slow_distance_m", 20.0))
        self.decel = float(cfg.get("decel_mps2", 3.0))
        self.path_margin = float(cfg.get("path_margin_m", 0.25))
        self.reset()

    @property
    def latched(self) -> bool:
        return self._latched

    def reset(self) -> None:
        self._latched = False

    def update(self, obstacles: list[ObstacleObservation],
               lane: LaneObservation, lane_width: float, *,
               path_offset: float = 0.0,
               kappa_limit: float | None = None,
               width_cap: float | None = None,
               corridor_half_width: float | None = None) -> ObstacleGateOutput:
        obstacle = None
        if obstacles:
            obstacle = nearest_in_path(
                obstacles, lane, lane_width, self.path_margin,
                path_offset=path_offset,
                kappa_limit=kappa_limit,
                width_cap=width_cap,
                corridor_half_width=corridor_half_width)
        if obstacle is None:
            return ObstacleGateOutput()
        if obstacle.forward <= self.stop_distance:
            self._latched = True
            return ObstacleGateOutput(stop=True, obstacle=obstacle,
                                      latched=True)
        if obstacle.forward <= self.slow_distance:
            cap = obstacle_speed_limit(
                obstacle, self.stop_distance, self.decel)
            return ObstacleGateOutput(cap=cap, obstacle=obstacle)
        return ObstacleGateOutput(obstacle=obstacle)


__all__ = ["ObstacleGateOutput", "StaticObstacleGate"]
