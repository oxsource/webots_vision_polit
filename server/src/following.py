"""E3.3.0 dynamic lead-vehicle following.

The follower consumes tracked monocular observations, not simulation truth.
It deliberately uses a gap-only proportional law:

    desired_gap = min_gap + time_gap * ego_speed
    target      = gain * (gap - desired_gap)

Per-frame monocular range rate is too noisy to use as a feed-forward term;
the tracker still reports it for diagnostics and lost-target decisions. A
hold latch prevents creeping into a stopped lead and is released only when
the gap law asks for 1.0 m/s or more. Losing the lead at close range is
handled conservatively: hold the brake until the track is reacquired.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from perception.lanes import LaneObservation
from perception.obstacles import obstacle_in_path
from perception.tracking import TrackedObstacle
from safety import clamp


@dataclass
class FollowingOutput:
    state: str = "disabled"
    speed_cap: float | None = None
    stop: bool = False
    leader: TrackedObstacle | None = None
    reason: str = "disabled"
    debug: dict = field(default_factory=dict)


class LeadFollower:
    def __init__(self, config: dict | None = None) -> None:
        cfg = config or {}
        self.enabled = bool(cfg.get("enabled", False))
        self.time_gap = float(cfg.get("time_gap_s", 1.2))
        self.min_gap = float(cfg.get("min_gap_m", 8.0))
        self.max_gap = float(cfg.get("max_gap_m", 26.0))
        self.stop_gap = float(cfg.get("stop_gap_m", 7.5))
        self.resume_target = float(cfg.get("resume_target_mps", 2.0))
        self.hold_margin = float(cfg.get("hold_gap_margin_m", 1.0))
        self.gain = float(cfg.get("gain_mps_per_m", 0.6))
        self.max_lead_speed = float(cfg.get("max_lead_speed_mps", 8.0))
        self.lost_hold_s = float(cfg.get("lost_hold_s", 0.4))
        self.lost_stop_gap = float(cfg.get("lost_stop_gap_m", 14.0))
        self.lost_speed = float(cfg.get("lost_speed_mps", 3.0))
        self.stale_track_s = float(cfg.get("stale_track_s", 0.20))
        self.lead_speed_alpha = clamp(
            float(cfg.get("lead_speed_alpha", 0.5)), 0.05, 1.0)
        self.path_margin = float(cfg.get("path_margin_m", 0.25))
        self.reset()

    def reset(self) -> None:
        self._held = False
        self._last_seen: float | None = None
        self._last_gap: float | None = None
        self._last_cap: float | None = None
        self._last_lead_speed = 0.0
        self._last_track_id: int | None = None
        self._leader_id: int | None = None
        self._filtered_lead_speed: float | None = None

    def _hold(self, gap: float, last: TrackedObstacle | None = None,
              reason: str = "lead_stop") -> FollowingOutput:
        self._held = True
        self._last_cap = 0.0
        return FollowingOutput(
            state="hold",
            speed_cap=0.0,
            stop=True,
            leader=last,
            reason=reason,
            debug={
                "state": "hold",
                "reason": reason,
                "gap": round(gap, 3),
                "target": 0.0,
                "held": True,
                "lead_speed": round(self._last_lead_speed, 3),
                "track_id": last.track_id if last is not None else self._last_track_id,
            },
        )

    def update(self, tracks: list[TrackedObstacle], lane: LaneObservation,
               lane_width: float, ego_speed: float,
               now: float) -> FollowingOutput:
        if not self.enabled:
            return FollowingOutput(reason="disabled")

        ego_speed = max(0.0, float(ego_speed))
        selected = None
        if self._leader_id is not None:
            selected = next(
                (track for track in tracks
                 if track.track_id == self._leader_id), None)
        if selected is not None:
            # Once a lead track is acquired, track continuity is more reliable
            # than a lane model extrapolated 20+ m into a 15 m-radius curve.
            # The path gate is still used for acquisition below.
            leader = selected if selected.missed_s <= self.stale_track_s else None
        else:
            candidates = [
                track for track in tracks
                if track.missed_s <= self.stale_track_s
                and obstacle_in_path(track, lane, lane_width, self.path_margin)
            ]
            leader = min(candidates, key=lambda item: item.forward, default=None)
            if leader is not None:
                self._leader_id = leader.track_id

        if leader is None:
            if self._last_seen is None:
                return FollowingOutput(
                    state="cruise", reason="no_leader",
                    debug={"state": "cruise", "reason": "no_leader"})
            age = max(0.0, now - self._last_seen)
            gap = self._last_gap if self._last_gap is not None else 0.0
            # A hold is a safety state: if the lead disappeared at close range
            # or we were already stopped behind it, do not creep forward on a
            # stale measurement. A lead lost far away is searched at low speed.
            if self._held or gap <= self.lost_stop_gap:
                output = self._hold(gap, reason="leader_lost")
                output.debug.update({
                    "state": "lost",
                    "reason": "leader_lost",
                    "lost_age_s": round(age, 3),
                })
                return output
            if age <= self.lost_hold_s and self._last_cap is not None:
                return FollowingOutput(
                    state="lost",
                    speed_cap=self._last_cap,
                    stop=False,
                    reason="leader_lost_hold",
                    debug={
                        "state": "lost",
                        "reason": "leader_lost_hold",
                        "gap": round(gap, 3),
                        "target": round(self._last_cap, 3),
                        "lost_age_s": round(age, 3),
                        "track_id": self._last_track_id,
                    },
                )
            return FollowingOutput(
                state="lost",
                speed_cap=self.lost_speed,
                stop=False,
                reason="leader_lost_cruise",
                debug={
                    "state": "lost",
                    "reason": "leader_lost_cruise",
                    "gap": round(gap, 3),
                    "target": round(self.lost_speed, 3),
                    "lost_age_s": round(age, 3),
                    "track_id": self._last_track_id,
                },
            )

        gap = max(0.0, float(leader.forward))
        raw_lead_speed = clamp(ego_speed + float(leader.range_rate),
                               0.0, self.max_lead_speed)
        if self._filtered_lead_speed is None:
            lead_speed = raw_lead_speed
        else:
            lead_speed = (self.lead_speed_alpha * raw_lead_speed
                          + (1.0 - self.lead_speed_alpha)
                          * self._filtered_lead_speed)
        self._filtered_lead_speed = lead_speed
        desired = min(self.max_gap, self.min_gap + self.time_gap * ego_speed)
        # Gap-only control is deliberate for E3.3.0: monocular range rate is
        # too noisy to be a reliable feed-forward term, while a proportional
        # gap law is stable and still settles at the lead speed.
        target = clamp(self.gain * (gap - desired),
                       0.0, self.max_lead_speed)

        self._last_seen = now
        self._last_gap = gap
        self._last_lead_speed = lead_speed
        self._last_track_id = leader.track_id

        if self._held:
            if target >= self.resume_target:
                self._held = False
            else:
                output = self._hold(gap, leader, reason="lead_stop")
                output.debug.update({
                    "desired_gap": round(desired, 3),
                    "lead_speed": round(lead_speed, 3),
                    "range_rate": round(leader.range_rate, 3),
                    "track_id": leader.track_id,
                })
                return output

        near_min_gap = gap <= self.min_gap + self.hold_margin
        if (gap <= self.stop_gap
                or (target <= self.resume_target and near_min_gap)):
            output = self._hold(gap, leader, reason="lead_stop")
            output.debug.update({
                "desired_gap": round(desired, 3),
                "lead_speed": round(lead_speed, 3),
                "range_rate": round(leader.range_rate, 3),
                "track_id": leader.track_id,
            })
            return output

        self._last_cap = target
        return FollowingOutput(
            state="follow",
            speed_cap=target,
            stop=False,
            leader=leader,
            reason="follow",
            debug={
                "state": "follow",
                "reason": "follow",
                "gap": round(gap, 3),
                "desired_gap": round(desired, 3),
                "lead_speed": round(lead_speed, 3),
                "range_rate": round(leader.range_rate, 3),
                "target": round(target, 3),
                "held": False,
                "track_id": leader.track_id,
            },
        )


__all__ = ["FollowingOutput", "LeadFollower"]
