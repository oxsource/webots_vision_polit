"""M0 passthrough pipeline: teleop command in, clamped control out.

Perception is intentionally absent here. The goal of M0 is to prove the
client -> JPEG -> TCP -> control -> vehicle.Driver path and the safety
fallbacks. M1 replaces this with lane detection + Pure Pursuit.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from safety import clamp


@dataclass
class TeleopCommand:
    speed: float = 0.0
    steer: float = 0.0
    brake: float = 1.0
    source: str = "init"


@dataclass
class Control:
    seq: int
    mode: str
    steer: float
    speed: float
    brake: float
    confidence: float = 1.0
    debug: dict = field(default_factory=dict)

    def to_header(self) -> dict:
        return {
            "seq": self.seq,
            "mode": self.mode,
            "steer": round(self.steer, 6),
            "speed": round(self.speed, 6),
            "brake": round(self.brake, 6),
            "confidence": round(self.confidence, 6),
            "debug": self.debug,
        }


class Pipeline:
    def __init__(self, max_speed: float, max_steer: float, speed_limit: float) -> None:
        self.max_speed = max(0.0, min(max_speed, speed_limit))
        self.max_steer = max_steer

    def step(self, frame: np.ndarray | None, header: dict, teleop: TeleopCommand) -> Control:
        if frame is None or frame.size == 0:
            return Control(seq=0, mode="stop", steer=0.0, speed=0.0, brake=1.0,
                           confidence=0.0, debug={"reason": "no_frame"})

        speed = clamp(teleop.speed, 0.0, self.max_speed)
        steer = clamp(teleop.steer, -self.max_steer, self.max_steer)
        brake = clamp(teleop.brake, 0.0, 1.0)
        if speed > 0.0:
            brake = 0.0
        mode = "auto" if speed > 0.0 else "stop"

        # Cheap liveness signal for M0; proves the JPEG actually decoded.
        mean = float(frame[::8, ::8].mean())
        debug = {
            "source": teleop.source,
            "frame_mean": round(mean, 2),
            "frame_shape": list(frame.shape),
            "client_v": round(float(header.get("v", 0.0)), 3),
        }
        return Control(seq=0, mode=mode, steer=steer, speed=speed, brake=brake, debug=debug)
