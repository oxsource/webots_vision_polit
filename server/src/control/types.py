"""Control output types shared across the pipeline, transport and logging.

Kept free of perception/decision imports so both the decision layer and the
transport/logging side can depend on it without cycles.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class TeleopCommand:
    speed: float = 0.0
    steer: float = 0.0
    brake: float = 1.0
    source: str = "init"
    mode: str = "auto"


@dataclass
class Control:
    seq: int
    mode: str
    steer: float
    speed: float
    brake: float
    confidence: float = 1.0
    debug: dict = field(default_factory=dict)
    vis: np.ndarray | None = field(default=None, repr=False)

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


__all__ = ["Control", "TeleopCommand"]
