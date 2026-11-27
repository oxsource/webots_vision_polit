"""E3.3.0 dynamic lead-vehicle following.

The follower consumes tracked observations, not simulation truth. It
deliberately uses a gap-only proportional law:

    desired_gap = min_gap + time_gap * ego_speed
    target      = gain * (gap - desired_gap)

Per-frame monocular range rate is too noisy to use as a feed-forward term;
the tracker still reports it for diagnostics and lost-target decisions. A
hold latch prevents creeping into a stopped lead and is released only when
the gap law asks for 1.0 m/s or more.

Lost-target policy. When the lead disappears, the ego-frame x gap alone is a
poor safety proxy on a curve: it understates the along-path gap, so a lead
that merely went around the bend looks dangerously close and the follower
stops searching. Where a sensor-backed range rate exists (radar/fusion, flagged
by ``sigma_rate``), the policy instead asks the real question "are we still
approaching?" and holds only when the last measured closing speed is positive
or the gap is inside the normal stop band. With only a monocular rate (too
noisy to trust) or no rate at all, it keeps the conservative gap heuristic.

Leader selection prefers a sensor-backed track over a monocular one for the
same object (co-located candidates), without skipping a genuinely closer,
distinct obstacle.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from perception.lanes import LaneObservation
from perception.obstacles import obstacle_in_path
from perception.tracking import TrackedObstacle
from common.safety import clamp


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
        # The gap law re-derives the speed target every 20 Hz frame and, with
        # the speed-dependent desired gap, forms an underdamped loop that the
        # policy's 3 m/s^2 slew turns into a ~1 Hz triangle (visible surge).
        # Smooth the *published* cap with an EMA plus an acceleration limit.
        # Hold/stop bypasses this and stays immediate.
        self.cap_tau_s = float(cfg.get("cap_filter_tau_s", 0.4))
        self.cap_accel = float(cfg.get("cap_accel_mps2", 1.2))
        # Option B: for sensor-backed leaders, feed the measured lead speed
        # forward and size the gap from it, so the ego speed leaves the law.
        self.acc_feedforward = bool(cfg.get("acc_feedforward", True))
        self.lost_hold_s = float(cfg.get("lost_hold_s", 0.4))
        self.lost_stop_gap = float(cfg.get("lost_stop_gap_m", 14.0))
        self.lost_speed = float(cfg.get("lost_speed_mps", 3.0))
        # Lost-target policy: trust a sensor-backed range rate (sigma_rate set
        # by radar fusion) to decide "hold vs search". Any closing speed beyond
        # the epsilon counts as still approaching.
        self.lost_use_closing_speed = bool(
            cfg.get("lost_use_closing_speed", True))
        self.lost_closing_epsilon = float(
            cfg.get("lost_closing_epsilon_mps", 0.3))
        # When lost with a trusted opening rate, cruise at the last measured lead
        # speed (not a fixed low speed) so the ego keeps station instead of
        # drifting back and eventually being lapped.
        self.lost_search_at_lead_speed = bool(
            cfg.get("lost_search_at_lead_speed", True))
        # Only honour a "still closing" hold inside this range; beyond it a
        # closing reading is phantom and holding would strand the ego.
        self.lost_hold_max_gap = float(
            cfg.get("lost_hold_max_gap_m", 28.0))
        # Prefer a sensor-backed observation over a monocular one that describes
        # the same object; do not skip a distinct obstacle that is merely closer.
        self.source_priority = list(
            cfg.get("source_priority", ["fusion", "radar", "mono"]))
        self.source_dedup_forward = float(
            cfg.get("source_dedup_forward_m", 2.0))
        self.source_dedup_lateral = float(
            cfg.get("source_dedup_lateral_m", 1.0))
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
        self._last_range_rate = 0.0
        self._last_rate_trusted = False
        self._last_track_id: int | None = None
        self._leader_id: int | None = None
        self._filtered_lead_speed: float | None = None
        # Smoothed published speed cap and the last update time for dt.
        self._cap_out = 0.0
        self._last_now: float | None = None

    def _source_rank(self, source: str) -> int:
        try:
            return self.source_priority.index(source)
        except ValueError:
            return len(self.source_priority)

    def _select_leader(self, tracks: list[TrackedObstacle],
                       lane: LaneObservation,
                       lane_width: float) -> TrackedObstacle | None:
        """Pick the nearest in-path track, preferring a sensor-backed source.

        A lower-priority candidate is dropped only when a higher-priority track
        describes the same object (co-located); a distinct obstacle that is
        merely closer is never skipped. With a single source (mono) every rank
        is equal and the choice is exactly "nearest forward".
        """
        candidates = [
            track for track in tracks
            if track.missed_s <= self.stale_track_s
            and obstacle_in_path(track, lane, lane_width, self.path_margin)
        ]
        preferred = []
        for cand in candidates:
            cand_rank = self._source_rank(cand.source)
            dominated = any(
                other is not cand
                and self._source_rank(other.source) < cand_rank
                and abs(other.forward - cand.forward) <= self.source_dedup_forward
                and abs(other.lateral - cand.lateral) <= self.source_dedup_lateral
                for other in candidates)
            if not dominated:
                preferred.append(cand)
        return min(preferred, key=lambda item: item.forward, default=None)

    def _smooth_cap(self, target: float, dt: float) -> float:
        """EMA + acceleration limit on the published follow speed cap.

        The raw gap law is intentionally left unchanged (it still decides hold
        and resume from ``target``); only what the pipeline consumes is damped,
        so the vehicle gets a gentle ramp instead of a 3 m/s^2 triangle. The
        hold/stop path bypasses this helper and stays immediate.
        """
        target = clamp(target, 0.0, self.max_lead_speed)
        prev = self._cap_out
        if self.cap_tau_s > 0.0:
            alpha = dt / (self.cap_tau_s + dt)
            desired = prev + alpha * (target - prev)
        else:
            desired = target
        if self.cap_accel > 0.0:
            step = self.cap_accel * dt
            desired = prev + clamp(desired - prev, -step, step)
        self._cap_out = clamp(desired, 0.0, self.max_lead_speed)
        return self._cap_out

    def _hold(self, gap: float, last: TrackedObstacle | None = None,
              reason: str = "lead_stop") -> FollowingOutput:
        self._held = True
        self._last_cap = 0.0
        # Restart the smoothing from standstill so a resume ramps up gently.
        self._cap_out = 0.0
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

        if self._last_now is None:
            dt = 0.05
        else:
            dt = clamp(now - self._last_now, 1e-3, 0.5)
        self._last_now = now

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
            leader = self._select_leader(tracks, lane, lane_width)
            if leader is not None:
                self._leader_id = leader.track_id

        if leader is None:
            if self._last_seen is None:
                return FollowingOutput(
                    state="cruise", reason="no_leader",
                    debug={"state": "cruise", "reason": "no_leader"})
            age = max(0.0, now - self._last_seen)
            gap = self._last_gap if self._last_gap is not None else 0.0
            closing = self._last_range_rate < -self.lost_closing_epsilon
            trusted = self.lost_use_closing_speed and self._last_rate_trusted
            # A hold is a safety state. If we were already stopped behind the
            # lead, keep holding UNLESS a trusted rate says the lead is pulling
            # away (opening) — then a stale hold would strand the ego while the
            # lead drives off and eventually laps it. With a sensor-backed rate,
            # hold only when still closing (or inside the stop band); a
            # monocular rate falls back to the conservative x-gap rule.
            if trusted:
                # A "closing" reading only justifies a hold inside the follow
                # envelope. Beyond it (e.g. a phantom closing at 30-60 m while
                # stopped) holding would strand the ego and let the lead lap it,
                # so release and search instead.
                must_hold = (gap <= self.stop_gap
                             or (closing and gap <= self.lost_hold_max_gap))
                hold_reason = "leader_lost_closing" if closing else "leader_lost"
                if self._held and not must_hold:
                    self._held = False
            else:
                must_hold = gap <= self.lost_stop_gap
                hold_reason = "leader_lost"
            if self._held or must_hold:
                output = self._hold(gap, reason=hold_reason)
                output.debug.update({
                    "state": "lost",
                    "reason": hold_reason,
                    "lost_age_s": round(age, 3),
                    "closing": closing,
                    "closing_speed": round(-self._last_range_rate, 3),
                    "rate_trusted": self._last_rate_trusted,
                })
                return output
            # Search speed. A fixed 3 m/s is slower than a 3.5-4 m/s lead, so
            # every lost frame let the gap grow: over laps the ego fell far
            # behind, lost the lane and got lapped. With a trusted rate that is
            # opening, match the last measured lead speed so the ego keeps
            # station and reacquires instead of drifting back.
            if trusted and self.lost_search_at_lead_speed:
                search_speed = clamp(max(self.lost_speed, self._last_lead_speed),
                                     0.0, self.max_lead_speed)
            else:
                search_speed = self.lost_speed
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
                speed_cap=search_speed,
                stop=False,
                reason="leader_lost_cruise",
                debug={
                    "state": "lost",
                    "reason": "leader_lost_cruise",
                    "gap": round(gap, 3),
                    "target": round(search_speed, 3),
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
        # Gap-only law. Kept for the hold/resume decision and for the monocular
        # speed, so locking/stop semantics are unchanged by option B below.
        target_gap = clamp(self.gain * (gap - desired),
                           0.0, self.max_lead_speed)

        self._last_seen = now
        self._last_gap = gap
        self._last_lead_speed = lead_speed
        self._last_track_id = leader.track_id
        # Remember the measurement the lost policy will reason about: a radar/
        # fusion rate carries sigma_rate and is trustworthy; a monocular slope
        # does not, so its sign is not used for the hold/search decision.
        self._last_range_rate = float(leader.range_rate)
        self._last_rate_trusted = leader.sigma_rate is not None

        if self._held:
            if target_gap >= self.resume_target:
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
                or (target_gap <= self.resume_target and near_min_gap)):
            output = self._hold(gap, leader, reason="lead_stop")
            output.debug.update({
                "desired_gap": round(desired, 3),
                "lead_speed": round(lead_speed, 3),
                "range_rate": round(leader.range_rate, 3),
                "track_id": leader.track_id,
            })
            return output

        # Option B: with a trustworthy lead-speed measurement (radar/fusion,
        # flagged by sigma_rate), feed the lead speed forward and size the gap
        # from the lead speed rather than the ego speed. The ego speed then
        # drops out of the algebraic law, which removes the ~1 Hz limit cycle
        # the ego-v feedback produced; the only remaining loop is the gap
        # integrator, which is well damped. Mono keeps the gap-only law.
        trusted = leader.sigma_rate is not None
        if self.acc_feedforward and trusted:
            desired_lead = min(self.max_gap,
                               self.min_gap + self.time_gap * lead_speed)
            publish_raw = clamp(lead_speed + self.gain * (gap - desired_lead),
                                0.0, self.max_lead_speed)
            law_desired = desired_lead
        else:
            publish_raw = target_gap
            law_desired = desired

        cap = self._smooth_cap(publish_raw, dt)
        self._last_cap = cap
        return FollowingOutput(
            state="follow",
            speed_cap=cap,
            stop=False,
            leader=leader,
            reason="follow",
            debug={
                "state": "follow",
                "reason": "follow",
                "gap": round(gap, 3),
                "desired_gap": round(law_desired, 3),
                "lead_speed": round(lead_speed, 3),
                "range_rate": round(leader.range_rate, 3),
                "target": round(cap, 3),
                "target_raw": round(publish_raw, 3),
                "acc": bool(self.acc_feedforward and trusted),
                "held": False,
                "track_id": leader.track_id,
            },
        )


__all__ = ["FollowingOutput", "LeadFollower"]
