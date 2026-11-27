"""Pure Pursuit lateral control + curvature-based speed limiting.

Sign convention:
  * lane model / ISO steering: +left
  * Webots ``setSteeringAngle``: +right
  * therefore the value sent to the client is ``-delta_iso``
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from perception.lanes import LaneObservation
from common.safety import clamp, rate_limit


@dataclass
class VehicleState:
    v: float = 0.0
    steer: float = 0.0
    yaw_rate: float = 0.0
    sim_time: float = 0.0


@dataclass
class PolicyConfig:
    wheelbase: float = 2.6
    max_steer: float = 0.6
    lookahead_min: float = 5.0
    lookahead_gain: float = 0.55
    lookahead_max: float = 9.0
    lat_accel_max: float = 2.0
    confidence_min: float = 0.35
    low_confidence_speed: float = 2.0
    speed_rate: float = 3.0
    steer_rate: float = 2.0
    steer_gain: float = 1.0


@dataclass
class PolicyOutput:
    steer: float
    speed: float
    brake: float = 0.0
    confidence: float = 0.0
    debug: dict = field(default_factory=dict)


class PurePursuitPolicy:
    def __init__(self, config: PolicyConfig | None = None) -> None:
        self.config = config or PolicyConfig()
        self._steer = 0.0
        self._speed = 0.0

    def reset(self) -> None:
        self._steer = 0.0
        self._speed = 0.0

    def act(self, obs: LaneObservation, state: VehicleState, target_speed: float,
            dt: float = 0.05, lateral_offset: float = 0.0) -> PolicyOutput:
        cfg = self.config
        dt = clamp(float(dt), 1e-3, 0.5)

        speed = max(0.0, float(target_speed))
        curvature = abs(obs.kappa)
        v_curve = math.sqrt(cfg.lat_accel_max / max(curvature, 1e-3))
        speed = min(speed, v_curve)
        if obs.confidence < cfg.confidence_min:
            speed = min(speed, cfg.low_confidence_speed)
        self._speed = rate_limit(self._speed, speed, cfg.speed_rate * dt)

        lookahead = clamp(cfg.lookahead_min + cfg.lookahead_gain * state.v,
                          cfg.lookahead_min, cfg.lookahead_max)
        y_target = obs.y_at(lookahead) + float(lateral_offset)
        alpha = math.atan2(y_target, lookahead)
        delta_iso = math.atan2(2.0 * cfg.wheelbase * math.sin(alpha), lookahead)
        steer_target = clamp(-delta_iso * cfg.steer_gain,
                             -cfg.max_steer, cfg.max_steer)
        self._steer = rate_limit(self._steer, steer_target, cfg.steer_rate * dt)

        return PolicyOutput(
            steer=self._steer,
            speed=self._speed,
            brake=0.0,
            confidence=obs.confidence,
            debug={
                "lookahead": round(lookahead, 3),
                "lateral_offset": round(float(lateral_offset), 3),
                "y_target": round(y_target, 3),
                "alpha": round(alpha, 4),
                "delta_iso": round(delta_iso, 4),
                "v_curve": round(v_curve, 3),
            },
        )
