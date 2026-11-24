"""Speed-unit boundary helpers.

The Webots vehicle library (vehicle.Driver) works in km/h, while the
protocol, server, and all algorithms work in m/s. Convert only at the
Webots boundary.
"""

from __future__ import annotations

MPS_TO_KMH = 3.6


def mps_to_kmh(speed_mps: float) -> float:
    return speed_mps * MPS_TO_KMH


def kmh_to_mps(speed_kmh: float) -> float:
    return speed_kmh / MPS_TO_KMH
