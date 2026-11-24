"""Small, dependency-free safety helpers used by the M0 passthrough server."""

from __future__ import annotations


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def rate_limit(previous: float, target: float, max_delta: float) -> float:
    if max_delta < 0:
        raise ValueError("max_delta must be non-negative")
    return previous + clamp(target - previous, -max_delta, max_delta)
