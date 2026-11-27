"""E3.2 empty-scene static-obstacle avoidance.

The first avoidance stage is deliberately narrow: when a static cone/car
blocks the ego lane, the front camera checks that the adjacent same-direction
lane is clear, then the car shifts laterally by one lane width, passes the
blocker and returns to the original lane.

There is no rear/side sensor. The scenario therefore assumes an empty rear
approach; this is a demo boundary, not a production lane-change claim. The
planner only chooses a lateral offset. The pipeline still owns stop/follow
gating and the final safety checks.

Outputs are expressed in the ego-lane model: ``offset`` is added to the lane
centre used by Pure Pursuit (+left). State machine:

    cruise -> shift -> pass -> return -> cruise

``shift``/``return`` ramp the offset at a bounded lateral rate; ``pass`` waits
until the blocker's last known forward distance has been cleared by travel.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from perception.lanes import LaneObservation
from perception.obstacles import (
    ObstacleObservation, nearest_in_path, obstacle_in_path,
)
from common.safety import clamp


@dataclass
class AvoidanceOutput:
    state: str = "cruise"
    offset: float = 0.0
    speed_cap: float | None = None
    blocker: ObstacleObservation | None = None
    reason: str = "cruise"
    debug: dict = field(default_factory=dict)

    @property
    def active(self) -> bool:
        return self.state != "cruise"


class AvoidancePlanner:
    def __init__(self, config: dict | None = None) -> None:
        cfg = config or {}
        self.enabled = bool(cfg.get("enabled", False))
        self.lane_offset = float(cfg.get("lane_offset_m", 0.0))
        self.trigger_distance = float(cfg.get("trigger_distance_m", 30.0))
        self.min_trigger_distance = float(
            cfg.get("min_trigger_distance_m", 18.0))
        self.adjacent_horizon = float(cfg.get("adjacent_horizon_m", 30.0))
        self.path_margin = float(cfg.get("path_margin_m", 0.25))
        self.path_kappa_limit = float(cfg.get("path_kappa_limit", 0.01))
        self.ego_half_width = float(cfg.get("ego_half_width_m", 0.95))
        self.speed = float(cfg.get("speed_mps", 4.0))
        self.offset_rate = float(cfg.get("offset_rate_mps", 1.6))
        self.pass_distance = float(cfg.get("pass_distance_m", 8.0))
        self.return_after = float(cfg.get("return_after_m", 12.0))
        self.complete_tolerance = float(cfg.get("complete_tolerance_m", 0.05))
        self.abort_on_adjacent = bool(cfg.get("abort_on_adjacent", False))
        self.assume_no_rear = bool(cfg.get("assume_no_rear_traffic", False))
        self.reset()

    def reset(self) -> None:
        self._state = "cruise"
        self._offset = 0.0
        self._target_offset = 0.0
        self._reason = "cruise"
        self._last_forward: float | None = None
        self._passed_distance = 0.0
        self._aborted = False
        self._last_lane_valid = True

    def update(self, lane: LaneObservation,
               obstacles: list[ObstacleObservation], lane_width: float,
               speed: float, dt: float = 0.05) -> AvoidanceOutput:
        if not self.enabled:
            self.reset()
            return AvoidanceOutput(reason="disabled")

        if not lane.valid:
            if self._state == "cruise":
                self.reset()
                return AvoidanceOutput(reason="lane_invalid")
            # Once committed, the target-lane camera keeps the lateral path
            # alive even if the original-lane detector loses its lines.
            lane_valid = False
        else:
            lane_valid = True

        lane_width = max(1.0, float(lane_width))
        target_offset = self.lane_offset if self.lane_offset > 0.0 else lane_width
        speed = max(0.0, float(speed))
        dt = clamp(float(dt), 1e-3, 0.5)
        self._aborted = False

        if lane_valid:
            blocker = nearest_in_path(
                obstacles, lane, lane_width, self.path_margin)
            adjacent = next(
                (item for item in obstacles
                 if item is not blocker
                 and item.forward <= self.adjacent_horizon
                 and obstacle_in_path(
                     item, lane, lane_width, self.path_margin,
                     path_offset=target_offset,
                     kappa_limit=self.path_kappa_limit)),
                None,
            )
            adjacent_clear = adjacent is None
        else:
            blocker = None
            adjacent_clear = True
        self._last_lane_valid = lane_valid
        if blocker is not None:
            self._last_forward = blocker.forward

        if self._state == "cruise":
            # lane_valid is guaranteed here; the invalid case reset above.
            if blocker is None:
                return self._output("cruise", "cruise", adjacent_clear, blocker)
            if blocker.forward > self.trigger_distance:
                return self._output("cruise", "too_far", adjacent_clear, blocker)
            if blocker.forward < self.min_trigger_distance:
                return self._output("cruise", "too_close", adjacent_clear, blocker)
            if not adjacent_clear:
                return self._output(
                    "cruise", "adjacent_blocked", adjacent_clear, blocker)
            # The lane is clear enough to start. Keep the planner active even
            # if the colour detector briefly drops the blocker; aborting a lane
            # change halfway is more dangerous than completing it.
            self._state = "shift"
            self._target_offset = target_offset
            self._offset = 0.0
            self._passed_distance = 0.0
            self._reason = "start"
            self._aborted = False
            started = True
        else:
            started = False

        # Adjacent traffic appearing after the decision aborts the lane change.
        # The empty-scene E3.2 scenario disables this because there is no rear
        # sensor and the only nearby object is the blocker itself.
        abort_reason = None
        if (self.abort_on_adjacent and self._state in ("shift", "pass")
                and not adjacent_clear):
            self._state = "return"
            self._target_offset = 0.0
            self._reason = "adjacent_blocked"
            self._aborted = True
            abort_reason = "adjacent_blocked"

        if self._state == "shift":
            self._offset = min(
                self._target_offset, self._offset + self.offset_rate * dt)
            if self._offset >= self._target_offset - self.complete_tolerance:
                self._offset = self._target_offset
                self._state = "pass"
                self._reason = "shift_complete"
                self._passed_distance = 0.0
            else:
                self._reason = "shift"
        elif self._state == "pass":
            if not lane_valid:
                self._passed_distance += speed * dt
            elif blocker is not None and blocker.forward <= self.pass_distance:
                self._passed_distance += speed * dt
            elif blocker is None and self._last_forward is not None \
                    and self._last_forward <= self.pass_distance + 2.0:
                self._passed_distance += speed * dt
            if self._passed_distance >= self.return_after:
                self._state = "return"
                self._target_offset = 0.0
                self._reason = "return"
            else:
                self._reason = "pass"
        elif self._state == "return":
            self._offset = max(0.0, self._offset - self.offset_rate * dt)
            if self._offset <= self.complete_tolerance:
                self._offset = 0.0
                self._target_offset = 0.0
                self._state = "cruise"
                self._reason = "complete"
            else:
                self._reason = "return"

        return self._output(
            self._state,
            "start" if started else (abort_reason or self._reason),
            adjacent_clear, blocker)

    def _output(self, state: str, reason: str, adjacent_clear: bool,
                blocker: ObstacleObservation | None) -> AvoidanceOutput:
        active = state != "cruise"
        debug = {
            "state": state,
            "reason": reason,
            "offset": round(self._offset, 3),
            "target_offset": round(self._target_offset, 3),
            "adjacent_clear": bool(adjacent_clear),
            "lane_valid": bool(self._last_lane_valid),
            "blocker_forward": round(blocker.forward, 3)
            if blocker is not None else None,
            "passed_distance": round(self._passed_distance, 3),
            "aborted": self._aborted,
            "rear_clear": "assumed_empty_scene"
            if self.assume_no_rear else "unknown",
        }
        return AvoidanceOutput(
            state=state,
            offset=self._offset,
            speed_cap=self.speed if active else None,
            blocker=blocker,
            reason=reason,
            debug=debug,
        )


__all__ = ["AvoidanceOutput", "AvoidancePlanner"]
