"""Vision autopilot pipeline: camera -> lane detection -> Pure Pursuit -> safety gate.

Two driving modes share the same frame/control protocol:
  * ``auto``   lane detection + Pure Pursuit (M1)
  * ``manual`` teleop steer/speed, kept as a debugging and takeover mode

The pipeline is stateful on purpose: lane fits are smoothed across frames,
steering/speed are rate limited, and sustained low confidence stops the car.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from perception.lanes import CameraModel, LaneDetector, LaneObservation
from perception.obstacles import (ObstacleDetector, ObstacleObservation,
                                  nearest_in_path, obstacle_speed_limit)
from policy.pure_pursuit import PolicyConfig, PurePursuitPolicy, VehicleState
from safety import clamp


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


class Pipeline:
    def __init__(
        self,
        max_speed: float,
        max_steer: float,
        speed_limit: float,
        camera: dict | None = None,
        lane: dict | None = None,
        policy: dict | None = None,
        safety: dict | None = None,
        obstacle: dict | None = None,
        detector: LaneDetector | None = None,
        obstacle_detector: ObstacleDetector | None = None,
        controller: PurePursuitPolicy | None = None,
    ) -> None:
        self.max_speed = max(0.0, min(max_speed, speed_limit))
        self.max_steer = max_steer
        lane_cfg = lane or {}
        safety_cfg = safety or {}
        obstacle_cfg = obstacle or {}
        self.low_confidence_speed = float(safety_cfg.get("low_confidence_speed", 2.0))
        self.stop_confidence = float(safety_cfg.get("stop_confidence", 0.12))
        self.stop_hold_s = float(safety_cfg.get("stop_hold_s", 0.6))
        self.max_heading = float(safety_cfg.get("max_heading_rad", 0.9))
        self.drift_hold_s = float(safety_cfg.get("drift_hold_s", 0.5))
        self.overspeed_margin = float(safety_cfg.get("overspeed_margin_mps", 2.0))
        self.overspeed_hold_s = float(safety_cfg.get("overspeed_hold_s", 1.0))
        self.stale_frame_s = float(safety_cfg.get("stale_frame_s", 0.5))
        self.obstacle_enabled = bool(
            obstacle_cfg.get("enabled", obstacle_detector is not None))
        self.stop_distance = float(obstacle_cfg.get("stop_distance_m", 6.0))
        self.slow_distance = float(obstacle_cfg.get("slow_distance_m", 20.0))
        self.obstacle_decel = float(obstacle_cfg.get("decel_mps2", 3.0))
        self.path_margin = float(obstacle_cfg.get("path_margin_m", 0.25))

        camera_model = CameraModel.from_config(camera)
        if detector is None:
            detector = LaneDetector(
                camera_model,
                lane_width=float(lane_cfg.get("width", 4.0)),
                s_min=float(lane_cfg.get("s_min", 6.8)),
                s_max=float(lane_cfg.get("s_max", 9.5)),
                reference_x=float(lane_cfg.get("reference_x", 7.0)),
                search_half_width=float(lane_cfg.get("search_half_width", 0.75)),
                value_min=int(lane_cfg.get("value_min", 140)),
                saturation_max=int(lane_cfg.get("saturation_max", 85)),
                smoothing=float(lane_cfg.get("smoothing", 0.55)),
                memory_s=float(lane_cfg.get("memory_s", 0.5)),
                line_bias=float(lane_cfg.get("line_bias", 0.0)),
                bootstrap_curvature=float(lane_cfg.get("bootstrap_curvature", 1.0 / 15.0)),
                bootstrap_cooldown_s=float(lane_cfg.get("bootstrap_cooldown_s", 0.5)),
                draw_debug=True,
            )
        self.detector = detector
        self.obstacle_detector = obstacle_detector
        if self.obstacle_enabled and self.obstacle_detector is None:
            bev = getattr(detector, "bev", None)
            self.obstacle_detector = ObstacleDetector(
                camera_model, obstacle_cfg, bev=bev)

        if controller is None:
            policy_cfg = policy or {}
            controller = PurePursuitPolicy(PolicyConfig(
                wheelbase=float(policy_cfg.get("wheelbase", 2.6)),
                max_steer=max_steer,
                lookahead_min=float(policy_cfg.get("lookahead_min", 5.0)),
                lookahead_gain=float(policy_cfg.get("lookahead_gain", 0.55)),
                lookahead_max=float(policy_cfg.get("lookahead_max", 9.0)),
                lat_accel_max=float(policy_cfg.get("lat_accel_max", 2.0)),
                confidence_min=float(policy_cfg.get("confidence_min", 0.35)),
                low_confidence_speed=self.low_confidence_speed,
                speed_rate=float(policy_cfg.get("speed_rate", 3.0)),
                steer_rate=float(policy_cfg.get("steer_rate", 2.0)),
                steer_gain=float(policy_cfg.get("steer_gain", 1.0)),
            ))
        self.controller = controller

        self._last_sim_time: float | None = None
        self._clock = 0.0
        self._low_conf_since: float | None = None
        self._drift_since: float | None = None
        self._overspeed_since: float | None = None
        self._last_frame_sig: int | None = None
        self._stale_since: float | None = None
        self._obstacle_stop_latched = False

    def _time(self, header: dict) -> tuple[float, float]:
        sim = header.get("sim_time")
        prev = self._last_sim_time
        if sim is None:
            self._clock += 0.05
            dt = 0.05
        else:
            sim = float(sim)
            if prev is not None and sim < prev - 0.5:
                self.reset()
            self._clock = sim
            dt = 0.05 if prev is None else clamp(sim - prev, 1e-3, 0.2)
        self._last_sim_time = self._clock
        return self._clock, dt

    def reset(self) -> None:
        self._low_conf_since = None
        self._drift_since = None
        self._overspeed_since = None
        self._stale_since = None
        self._obstacle_stop_latched = False
        self.controller.reset()

    def _stop(self, debug: dict, confidence: float = 0.0) -> Control:
        # Latch the triggering condition: do not clear timers here, otherwise a
        # persistent fault (e.g. a frozen frame) cycles stop/resume every hold
        # period. Callers that stop for a non-fault reason call reset() first.
        self.controller.reset()
        return Control(seq=0, mode="stop", steer=0.0, speed=0.0, brake=1.0,
                       confidence=confidence, debug=debug)

    def step(self, frame: np.ndarray | None, header: dict,
             teleop: TeleopCommand) -> Control:
        now, dt = self._time(header)
        if frame is None or frame.size == 0:
            self.reset()
            return self._stop({"reason": "no_frame"})

        target = clamp(float(teleop.speed), 0.0, self.max_speed)
        if teleop.mode == "manual":
            return self._manual(frame, target, teleop, header, now)

        if target <= 0.0:
            # Keep the lane tracker warm while stopped so a restart on a curve
            # does not require a cold start.
            obs = self._detect(frame, now)
            debug = {"reason": "zero_speed", "mode": "auto"}
            if obs is not None:
                debug.update({
                    "e": round(obs.e, 4),
                    "psi": round(obs.psi, 4),
                    "confidence": round(obs.confidence, 3),
                    "lane": obs.debug,
                })
            self.reset()
            control = self._stop(debug, obs.confidence if obs else 0.0)
            control.vis = obs.vis if obs else None
            return control
        return self._auto(frame, header, target, now, dt)

    def _detect(self, frame: np.ndarray, now: float) -> LaneObservation | None:
        try:
            return self.detector.detect(frame, now)
        except Exception:
            return None

    def _manual(self, frame: np.ndarray, target: float, teleop: TeleopCommand,
                header: dict, now: float) -> Control:
        steer = clamp(float(teleop.steer), -self.max_steer, self.max_steer)
        brake = 0.0 if target > 0.0 else 1.0
        if target <= 0.0:
            self.reset()
        mean = float(frame[::8, ::8].mean())
        # Keep lane state warm for a manual -> auto takeover.
        obs = self._detect(frame, now)
        debug = {
            "source": "teleop",
            "frame_mean": round(mean, 2),
            "client_v": round(float(header.get("v", 0.0)), 3),
        }
        if obs is not None:
            debug.update({
                "e": round(obs.e, 4),
                "psi": round(obs.psi, 4),
                "confidence": round(obs.confidence, 3),
                "lane": obs.debug,
            })
        return Control(
            seq=0,
            mode="manual" if target > 0.0 else "stop",
            steer=steer,
            speed=target,
            brake=brake,
            confidence=1.0,
            debug=debug,
            vis=obs.vis if obs else None,
        )

    def _auto(self, frame: np.ndarray, header: dict, target: float,
              now: float, dt: float) -> Control:
        t0 = time.perf_counter()
        try:
            obs = self.detector.detect(frame, now)
        except Exception as exc:  # never keep driving on a perception bug
            return self._stop({"reason": "perception_error", "error": str(exc)})
        t1 = time.perf_counter()

        obstacles: list[ObstacleObservation] = []
        obstacle_error: str | None = None
        if self.obstacle_enabled and self.obstacle_detector is not None:
            try:
                obstacles = self.obstacle_detector.detect(frame, now)
            except Exception as exc:
                obstacle_error = str(exc)
        if obs.vis is not None and self.obstacle_detector is not None:
            obs.vis = self.obstacle_detector.draw(obs.vis, obstacles)
        t2 = time.perf_counter()

        state = VehicleState(
            v=max(0.0, float(header.get("v", 0.0))),
            steer=float(header.get("steer", 0.0)),
            yaw_rate=float(header.get("yaw_rate", 0.0)),
            sim_time=now,
        )
        debug = {
            "e": round(obs.e, 4),
            "psi": round(obs.psi, 4),
            "kappa": round(obs.kappa, 5),
            "confidence": round(obs.confidence, 3),
            "lane": obs.debug,
            "target": round(target, 3),
            "perception_ms": round((t1 - t0) * 1000.0, 3),
            "obstacle_ms": round((t2 - t1) * 1000.0, 3),
        }
        if obstacles:
            debug["obstacles"] = [item.to_dict() for item in obstacles]

        signature = hash(frame[::16, ::16].tobytes())
        if signature == self._last_frame_sig:
            if self._stale_since is None:
                self._stale_since = now
            if now - self._stale_since >= self.stale_frame_s:
                return self._stop({**debug, "reason": "stale_frame"},
                                  obs.confidence)
            debug["stale"] = True
        else:
            self._stale_since = None
        self._last_frame_sig = signature

        if not obs.valid:
            return self._stop({**debug, "reason": "lane_lost"}, obs.confidence)
        if obstacle_error is not None:
            return self._stop(
                {**debug, "reason": "obstacle_perception_error",
                 "error": obstacle_error}, obs.confidence)
        if self._obstacle_stop_latched:
            debug["target"] = 0.0
            control = self._stop(
                {**debug, "reason": "obstacle_stop", "latched": True},
                obs.confidence)
            control.vis = obs.vis
            return control

        if state.v > self.max_speed + self.overspeed_margin:
            if self._overspeed_since is None:
                self._overspeed_since = now
            if now - self._overspeed_since >= self.overspeed_hold_s:
                return self._stop({**debug, "reason": "overspeed"},
                                  obs.confidence)
            debug["overspeed"] = True
        else:
            self._overspeed_since = None

        # rear_offset is logged for diagnosis, but short-arc curvature noise
        # makes it unsuitable as an online gate; heading is the stable signal.
        drift = abs(obs.psi) > self.max_heading
        if drift:
            if self._drift_since is None:
                self._drift_since = now
            if now - self._drift_since >= self.drift_hold_s:
                return self._stop({**debug, "reason": "lane_geometry",
                                   "rear_offset": round(obs.rear_offset, 3)},
                                  obs.confidence)
            debug["drift"] = True
        else:
            self._drift_since = None

        mode = "auto"
        if obs.confidence < self.stop_confidence:
            if self._low_conf_since is None:
                self._low_conf_since = now
            if now - self._low_conf_since >= self.stop_hold_s:
                return self._stop({**debug, "reason": "low_confidence"},
                                  obs.confidence)
            mode = "degraded"
        else:
            self._low_conf_since = None
        if drift:
            mode = "degraded"
            target = min(target, self.low_confidence_speed)

        # E3.1 only follows/stops for static obstacles in the ego lane. It
        # deliberately does not add a lateral avoidance path yet.
        obstacle = None
        if obstacles:
            lane_width = float(getattr(self.detector, "lane_width", 3.5))
            obstacle = nearest_in_path(
                obstacles, obs, lane_width, self.path_margin)
        if obstacle is not None:
            debug["obstacle"] = obstacle.to_dict()
            if obstacle.forward <= self.stop_distance:
                self._obstacle_stop_latched = True
                debug["target"] = 0.0
                control = self._stop(
                    {**debug, "reason": "obstacle_stop"}, obs.confidence)
                control.vis = obs.vis
                return control
            if obstacle.forward <= self.slow_distance:
                cap = obstacle_speed_limit(
                    obstacle, self.stop_distance, self.obstacle_decel)
                debug["obstacle_cap"] = round(cap, 3)
                if cap < target:
                    target = cap
                    if mode == "auto":
                        mode = "follow"
        debug["target"] = round(target, 3)

        out = self.controller.act(obs, state, target, dt)
        debug["policy"] = out.debug
        debug["policy_ms"] = round((time.perf_counter() - t2) * 1000.0, 3)
        return Control(
            seq=0,
            mode=mode,
            steer=clamp(out.steer, -self.max_steer, self.max_steer),
            speed=clamp(out.speed, 0.0, self.max_speed),
            brake=clamp(out.brake, 0.0, 1.0),
            confidence=obs.confidence,
            debug=debug,
            vis=obs.vis,
        )


__all__ = ["Control", "LaneObservation", "Pipeline", "TeleopCommand"]
