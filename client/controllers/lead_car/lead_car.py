"""Scenario-only lead-car controller for E3.3.0.

The lead car follows the same parametric lane centre used by the track
generator. This is deliberately a supervisor path actor: the ego autopilot
never reads the actor pose, it only sees the blue car through its camera.

Arguments (from ``controllerArgs``):
    1. start arc length s0 [m]
    2. lane index (0 = rightmost)
    3. fallback constant speed [m/s]
    4. optional time profile ``t:speed,t:speed,...`` (linear interpolation)
"""

from __future__ import annotations

import sys
from pathlib import Path

from controller import Supervisor

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "server" / "src"))

from eval.track import Track  # noqa: E402


def parse_profile(text: str) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        try:
            time_text, speed_text = item.split(":", 1)
            points.append((float(time_text), float(speed_text)))
        except ValueError:
            continue
    points.sort(key=lambda point: point[0])
    return points


def speed_at(points: list[tuple[float, float]], fallback: float,
             now: float) -> float:
    if not points:
        return fallback
    if now <= points[0][0]:
        return points[0][1]
    for (t0, v0), (t1, v1) in zip(points, points[1:]):
        if now <= t1:
            span = max(t1 - t0, 1e-6)
            return v0 + (v1 - v0) * ((now - t0) / span)
    return points[-1][1]


def main() -> None:
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())
    args = sys.argv[1:]
    s = float(args[0]) if len(args) > 0 else 30.0
    lane = int(args[1]) if len(args) > 1 else 0
    fallback = float(args[2]) if len(args) > 2 else 4.0
    profile = parse_profile(args[3]) if len(args) > 3 else []
    track = Track.load()
    node = robot.getSelf()
    translation = node.getField("translation")
    rotation = node.getField("rotation")
    print(
        f"[lead_car] s={s:.2f} lane={lane} speed={fallback:.2f} "
        f"profile={profile}",
        flush=True,
    )

    last_time = robot.getTime()
    while robot.step(timestep) != -1:
        now = robot.getTime()
        elapsed = max(0.0, min(0.2, now - last_time))
        last_time = now
        speed = speed_at(profile, fallback, now)
        s = (s + speed * elapsed) % track.length
        x, y, yaw, _ = track.lane_pose(s, lane)
        translation.setSFVec3f([x, y, 0.4])
        rotation.setSFRotation([0.0, 0.0, 1.0, yaw])


if __name__ == "__main__":
    main()
