#!/usr/bin/env python3
"""E3.3.0 server: camera -> lane/obstacle/tracking -> follow/stop/avoid -> TCP control.

Run from anywhere:
    python3 server/src/main.py --speed 0

Then open client/worlds/track.wbt in Webots. The server receives JPEG frames,
runs classical lane detection + Pure Pursuit (auto mode) or teleop commands,
and writes artifacts/run_<id>/ with the control trace, previews, lane overlays
and ground-truth cross-track metrics.
"""

from __future__ import annotations

import argparse
import json
import signal
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from faults import MODES, FaultInjector
from eval.logger import RunLogger
from pipeline import Control, Pipeline
from protocol import (CONTROL, ERROR, FRAME, HELLO, HELLO_ACK, VERSION,
                      ProtocolError, recv_message, send_message)
from teleop import TeleopState
from perception.radar import apply_follow_tuning
from perception.surround import SurroundBEV
from eval.track import Track, TrackEvaluator

BASE_DIR = Path(__file__).resolve().parents[1]
CONFIG_PATH = BASE_DIR / "config.json"


def load_config() -> dict:
    config = {
        "host": "127.0.0.1",
        "port": 8765,
        "max_speed": 8.0,
        "speed_limit": 8.0,
        "max_steer": 0.6,
        "start_speed": 0.0,
        "start_mode": "auto",
        "display": False,
        "save_preview": True,
        "preview_every": 5,
        "save_frames": True,
        "frame_every": 20,
        "save_overlay": True,
        "save_surround": True,
        "overlay_every": 10,
        "record_max": 0,
        "artifacts_dir": "artifacts",
        "camera": {
            "width": 640, "height": 480, "fov": 1.2,
            "pitch": 0.20, "mount_x": 3.2, "mount_z": 1.30,
        },
        "lane": {
            "width": 3.5, "s_min": 6.8, "s_max": 9.5, "reference_x": 7.0,
            "search_half_width": 0.75, "value_min": 140, "saturation_max": 85,
            "smoothing": 0.55, "memory_s": 0.5,
            "line_bias": 0.17, "bootstrap_curvature": 0.0667,
            "bootstrap_cooldown_s": 0.5,
        },
        "policy": {
            "wheelbase": 2.6, "lookahead_min": 5.0, "lookahead_gain": 0.55,
            "lookahead_max": 9.0, "lat_accel_max": 5.0, "confidence_min": 0.35,
            "low_confidence_speed": 2.0, "speed_rate": 3.0, "steer_rate": 2.0,
            "steer_gain": 1.0,
        },
        "safety": {
            "stop_confidence": 0.12, "stop_hold_s": 0.6,
            "low_confidence_speed": 2.0, "max_heading_rad": 0.9,
            "drift_hold_s": 0.5,
            "overspeed_margin_mps": 2.0, "overspeed_hold_s": 1.0,
            "stale_frame_s": 0.5,
        },
        "obstacle": {
            "enabled": True,
            "min_forward_m": 6.0, "max_forward_m": 32.0,
            "max_abs_lateral_m": 4.2,
            "path_margin_m": 0.25, "stop_distance_m": 8.0,
            "slow_distance_m": 30.0, "decel_mps2": 3.0,
            "memory_s": 0.25, "draw_debug": True,
            "classes": {},
        },
        "avoidance": {
            "enabled": False,
            "trigger_distance_m": 30.0, "min_trigger_distance_m": 18.0,
            "lane_offset_m": 3.5, "speed_mps": 4.0,
            "offset_rate_mps": 1.6, "adjacent_horizon_m": 30.0,
            "path_margin_m": 0.25, "path_kappa_limit": 0.01,
            "ego_half_width_m": 0.95, "pass_distance_m": 8.0,
            "return_after_m": 12.0, "complete_tolerance_m": 0.05,
            "abort_on_adjacent": False,
            "assume_no_rear_traffic": True,
        },
        "following": {
            "enabled": False,
            "time_gap_s": 1.5, "min_gap_m": 10.0, "max_gap_m": 28.0,
            "stop_gap_m": 9.0, "resume_target_mps": 2.0,
            "hold_gap_margin_m": 1.0,
            "gain_mps_per_m": 0.6,
            "max_lead_speed_mps": 8.0,
            "cap_filter_tau_s": 0.4, "cap_accel_mps2": 1.2,
            "acc_feedforward": True,
            "track_gate_forward_m": 4.0, "track_gate_lateral_m": 1.5,
            "obstacle_max_abs_lateral_m": 20.0,
            "track_max_missed_s": 0.8, "track_rate_window_s": 0.8,
            "track_min_rate_samples": 4,
            "max_range_rate_mps": 8.0, "stale_track_s": 0.2,
            "lost_hold_s": 0.4, "lost_stop_gap_m": 15.0,
            "lost_speed_mps": 3.0,
            "lost_use_closing_speed": True, "lost_closing_epsilon_mps": 0.3,
            "lost_search_at_lead_speed": True, "lost_hold_max_gap_m": 28.0,
            "source_priority": ["fusion", "radar", "mono"],
            "source_dedup_forward_m": 2.0, "source_dedup_lateral_m": 1.0,
            "lead_speed_alpha": 0.5,
            "path_margin_m": 0.25,
        },
        "radar": {
            "enabled": False,
            "mount_x": 3.2,
            "target_center_offset_m": 1.35,
            "target_overhang_m": 0.35,
            "range_bias_m": 0.08,
            "lateral_sign": -1.0,
            "min_range_m": 2.0,
            "max_range_m": 80.0,
            "gate_range_m": 3.0,
            "gate_lateral_m": 2.0,
            "path_margin_m": 0.25,
            "rate_alpha": 0.3,
            "coast_s": 0.3,
            "ttc_min_closing_mps": 0.5,
            "extra_width_m": 1.8,
            "sigma_range_m": 0.12,
            "sigma_rate_mps": 0.2,
            "max_targets": 12,
            "confirm_mono_cars": True,
            "follow_hold_gap_margin_m": 2.5,
        },
        "fault": {
            "mode": "none", "start_s": 0.0, "duration_s": 0.0,
            "severity": 0.5, "side": "right", "period": 30, "seed": 7,
        },
    }
    if CONFIG_PATH.exists():
        user = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        for key, value in user.items():
            if isinstance(value, dict) and isinstance(config.get(key), dict):
                config[key].update(value)
            else:
                config[key] = value
    return config


def parse_args(config: dict) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Webots vision autopilot E3.2 server")
    parser.add_argument("--host", default=config["host"])
    parser.add_argument("--port", type=int, default=config["port"])
    parser.add_argument("--speed", type=float, default=config["start_speed"],
                        help="initial cruise/teleop speed (m/s)")
    parser.add_argument("--steer", type=float, default=0.0,
                        help="initial manual steering angle (rad, positive=right)")
    parser.add_argument("--manual", action="store_true",
                        help="start in manual teleop mode instead of auto")
    parser.add_argument("--avoid", action="store_true",
                        help="enable E3.2 empty-scene lane-change avoidance")
    parser.add_argument("--radar", action="store_true",
                        help="enable radar+camera fusion (implies --follow)")
    parser.add_argument("--follow", action="store_true",
                        help="enable E3.3.0 dynamic lead-vehicle following")
    parser.add_argument("--display", action="store_true", default=config["display"],
                        help="show the incoming camera stream with OpenCV")
    parser.add_argument("--no-preview", action="store_true",
                        help="do not write latest.jpg")
    parser.add_argument("--no-frames", action="store_true",
                        help="do not write sampled JPEG frames")
    parser.add_argument("--record-all", action="store_true",
                        help="record every frame for replay regression")
    parser.add_argument("--max-sim-seconds", type=float, default=None,
                        help="stop the run after this simulation time (0 = off)")
    parser.add_argument("--no-obstacle", action="store_true",
                        help="disable the static-obstacle gate (SR road recording)")
    parser.add_argument("--lane-search-half-width", type=float, default=None,
                        help="override the lane tracker search half-width (m)")
    parser.add_argument("--max-laps", type=float, default=None,
                        help="stop after this many laps (0 = off)")
    parser.add_argument("--stall-seconds", type=float, default=None,
                        help="stop after the controller stays in stop mode this long (0 = off)")
    parser.add_argument("--record-max", type=int, default=0,
                        help="stop recording after N frames (0 = unlimited)")
    parser.add_argument("--overlay-every", type=int, default=None,
                        help="save a lane BEV overlay every N frames (default config)")
    parser.add_argument("--fault", choices=MODES, default=None,
                        help="fault mode: blur|noise|darken|occlude|black|missing|freeze")
    parser.add_argument("--fault-after", type=float, default=None,
                        help="fault start time (sim seconds)")
    parser.add_argument("--fault-duration", type=float, default=None,
                        help="fault duration (sim seconds, 0 = until end)")
    parser.add_argument("--fault-severity", type=float, default=None,
                        help="fault severity 0..1")
    parser.add_argument("--fault-side", choices=("left", "right"), default=None)
    parser.add_argument("--fault-period", type=int, default=None,
                        help="drop one frame every N frames for mode=missing")
    parser.add_argument("--fault-seed", type=int, default=None)
    return parser.parse_args()


def fault_config(config: dict, args: argparse.Namespace) -> dict:
    cfg = dict(config.get("fault", {}))
    for key, value in (
        ("mode", args.fault), ("start_s", args.fault_after),
        ("duration_s", args.fault_duration), ("severity", args.fault_severity),
        ("side", args.fault_side), ("period", args.fault_period),
        ("seed", args.fault_seed),
    ):
        if value is not None:
            cfg[key] = value
    return cfg


def handshake(conn: socket.socket, run_id: str, speed_limit: float,
              mode: str) -> dict:
    hello = recv_message(conn, timeout=5.0)
    if hello.msg_type != HELLO:
        send_message(conn, ERROR, hello.seq, {"message": "hello expected"})
        raise ProtocolError(f"hello expected, got type {hello.msg_type}")
    if hello.header.get("proto") != VERSION:
        send_message(conn, ERROR, hello.seq,
                     {"message": f"unsupported proto {hello.header.get('proto')}"})
        raise ProtocolError(f"unsupported proto {hello.header.get('proto')}")

    camera = hello.header.get("camera", {})
    print(
        f"[server] hello: track={hello.header.get('track')} "
        f"camera={camera.get('w')}x{camera.get('h')} fov={camera.get('fov')} "
        f"vehicle={hello.header.get('vehicle')}",
        flush=True,
    )
    send_message(conn, HELLO_ACK, 0, {
        "ok": True,
        "proto": VERSION,
        "run_id": run_id,
        "speed_limit": speed_limit,
        "mode": mode,
    })
    return hello.header


def decode_cameras(msg) -> tuple[dict[str, np.ndarray], dict[str, bytes]]:
    """Split a frame payload into named JPEGs.

    New clients send ``header["cameras"]`` with byte offsets; old clients send
    one JPEG as the whole payload, which is treated as the front camera.
    """
    specs = msg.header.get("cameras")
    if not isinstance(specs, list) or not specs:
        if not msg.payload:
            return {}, {}
        frame = cv2.imdecode(np.frombuffer(msg.payload, np.uint8),
                             cv2.IMREAD_COLOR)
        if frame is None:
            return {}, {}
        return {"front": frame}, {"front": msg.payload}

    frames: dict[str, np.ndarray] = {}
    jpegs: dict[str, bytes] = {}
    payload = msg.payload or b""
    for spec in specs[:8]:
        if not isinstance(spec, dict):
            continue
        name = str(spec.get("name", "camera"))
        try:
            offset = int(spec.get("offset", 0))
            length = int(spec.get("length", 0))
        except (TypeError, ValueError):
            continue
        if offset < 0 or length <= 0 or offset + length > len(payload):
            continue
        data = payload[offset:offset + length]
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            continue
        frames[name] = frame
        jpegs[name] = data
    return frames, jpegs


def annotate(frame: np.ndarray, control: Control, latency_ms: float) -> np.ndarray:
    vis = frame.copy()
    debug = control.debug
    lines = [
        f"v={float(debug.get('client_v', 0.0)):5.1f} m/s  e={float(debug.get('e', 0.0)):+.2f} m",
        f"psi={float(debug.get('psi', 0.0)):+.3f}  conf={control.confidence:.2f}",
        f"cmd speed={control.speed:4.1f} steer={control.steer:+.2f}",
        f"mode={control.mode} latency={latency_ms:5.1f} ms",
    ]
    for i, text in enumerate(lines):
        cv2.putText(vis, text, (12, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.62, (0, 255, 0), 2, cv2.LINE_AA)
    return vis


def handle_client(conn: socket.socket, addr, args, config, pipeline: Pipeline,
                  teleop: TeleopState, logger: RunLogger, evaluator: TrackEvaluator,
                  injector: FaultInjector, stop_event: threading.Event,
                  run_id: str) -> None:
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    client_info = handshake(conn, run_id, pipeline.max_speed, teleop.snapshot().mode)
    logger.note_client(client_info)
    surround = SurroundBEV.from_hello(client_info, config)
    if surround is not None:
        print(f"[server] surround BEV: {len(surround.cameras)} cameras "
              f"({', '.join(c.name for c in surround.cameras)})", flush=True)
    print(f"[server] client connected from {addr}", flush=True)

    display_enabled = args.display
    preview_every = int(config.get("preview_every", 5))
    overlay_every = int(config.get("overlay_every", 10))
    save_frames = (bool(config.get("save_frames", True)) or args.record_all) \
        and not args.no_frames
    frame_every = 1 if args.record_all else int(config.get("frame_every", 20))
    record_max = args.record_max if args.record_max > 0 else int(
        config.get("record_max", 0))
    max_laps = float(config.get("max_laps", 0.0) or 0.0)
    stall_seconds = float(config.get("stall_seconds", 0.0) or 0.0)
    stop_since = None
    frames = 0
    report_start = time.monotonic()
    last_seq = -1

    try:
        while not stop_event.is_set():
            try:
                msg = recv_message(conn, timeout=2.0)
            except socket.timeout:
                print("[server] no frame for 2 s; closing client", flush=True)
                break

            if msg.msg_type != FRAME:
                continue
            last_seq = msg.seq

            t0 = time.perf_counter()
            camera_frames, camera_jpegs = decode_cameras(msg)
            frame = camera_frames.get("front")
            sim_time = float(msg.header.get("sim_time", 0.0) or 0.0)
            frame = injector.apply(frame, sim_time, msg.seq)
            fault_mode = injector.mode_at(sim_time)
            surround_lane = None
            if surround is not None:
                try:
                    surround_lane = surround.lane_observation(
                        camera_frames,
                        float(config.get("lane", {}).get("reference_x", 7.0)))
                except Exception as exc:
                    print(f"[server] surround lane fallback: {exc}", flush=True)
            control = pipeline.step(frame, msg.header, teleop.snapshot(),
                                    surround_lane=surround_lane)
            control.seq = msg.seq
            send_message(conn, CONTROL, msg.seq, control.to_header())
            latency_ms = (time.perf_counter() - t0) * 1000.0

            gt = None
            gps = msg.header.get("gps")
            if gps and len(gps) >= 2:
                gt = evaluator.update(float(gps[0]), float(gps[1]))
            logger.log(msg.seq, msg.header, control, latency_ms, len(msg.payload),
                       gt, fault_mode)

            # End the run on a completed lap or a persistent stop, so a
            # "record the whole route" invocation returns by itself instead
            # of recording a stopped car until the wall-clock timeout.
            max_sim = float(config.get("max_sim_seconds", 0.0) or 0.0)
            if max_sim > 0.0 and sim_time >= max_sim:
                print(f"[server] sim cap {max_sim:.1f} s reached; closing run",
                      flush=True)
                stop_event.set()
                break
            if stall_seconds > 0.0:
                if control.mode == "stop":
                    if stop_since is None:
                        stop_since = sim_time
                    elif sim_time - stop_since >= stall_seconds:
                        print(f"[server] stopped for {sim_time - stop_since:.1f} s; "
                              "closing run", flush=True)
                        stop_event.set()
                        break
                else:
                    stop_since = None
            if (max_laps > 0.0 and gt
                    and float(gt.get("laps", 0.0)) >= max_laps):
                print(f"[server] lap cap {max_laps:.2f} reached "
                      f"({float(gt['laps']):.2f}); closing run", flush=True)
                stop_event.set()
                break
            write_preview = config.get("save_preview", True) and not args.no_preview
            if write_preview:
                logger.save_preview(frame, msg.seq, preview_every)
            if save_frames:
                logger.save_frame_jpeg(camera_jpegs.get("front", b""), msg.seq,
                                       frame_every, record_max)
            if config.get("save_overlay", True):
                logger.save_overlay(control.vis, msg.seq, overlay_every)
            if (surround is not None and config.get("save_surround", True)
                    and msg.seq % max(1, overlay_every) == 0):
                lane_debug = dict(control.debug.get("ego_lane") or {})
                lane_debug.setdefault("kappa", control.debug.get("kappa", 0.0))
                surround_vis = surround.render(camera_frames, lane_debug)
                logger.save_surround(surround_vis, msg.seq, 1)

            if display_enabled and frame is not None:
                try:
                    cv2.imshow("vision-autopilot", annotate(frame, control, latency_ms))
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        stop_event.set()
                except cv2.error as exc:
                    print(f"[server] display disabled: {exc}", flush=True)
                    display_enabled = False

            frames += 1
            now = time.monotonic()
            if now - report_start >= 1.0:
                fps = frames / (now - report_start)
                print(
                    f"[server] seq={msg.seq} fps={fps:4.1f} "
                    f"lat={latency_ms:5.1f}ms "
                    f"v={float(msg.header.get('v', 0.0)):5.2f} "
                    f"e={float(control.debug.get('e', 0.0)):+.2f} "
                    f"conf={control.confidence:.2f} "
                    f"cmd=({control.speed:4.2f} m/s, {control.steer:+.3f} rad) "
                    f"{control.mode}"
                    + (f" fault={fault_mode}" if fault_mode else ""),
                    flush=True,
                )
                frames = 0
                report_start = now

    except (ConnectionError, ProtocolError, OSError) as exc:
        print(f"[server] client error: {exc}", flush=True)
    finally:
        print(f"[server] client disconnected (last seq {last_seq}, "
              f"track {client_info.get('track')})", flush=True)


def main() -> None:
    config = load_config()
    args = parse_args(config)
    if args.avoid and args.follow:
        raise SystemExit("--avoid and --follow are mutually exclusive")
    if args.max_sim_seconds is not None:
        config["max_sim_seconds"] = float(args.max_sim_seconds)
    if args.no_obstacle:
        config.setdefault("obstacle", {})["enabled"] = False
    if args.overlay_every is not None:
        config["overlay_every"] = max(1, int(args.overlay_every))
    if args.lane_search_half_width is not None:
        config.setdefault("lane", {})["search_half_width"] = float(
            args.lane_search_half_width)
    if args.max_laps is not None:
        config["max_laps"] = float(args.max_laps)
    if args.stall_seconds is not None:
        config["stall_seconds"] = float(args.stall_seconds)
    if args.avoid:
        config.setdefault("avoidance", {})["enabled"] = True
    if args.follow:
        config.setdefault("following", {})["enabled"] = True
    if args.radar:
        config.setdefault("radar", {})["enabled"] = True
        if not args.follow and not args.avoid:
            # The prototype fuses radar into the following behaviour only.
            config.setdefault("following", {})["enabled"] = True
        apply_follow_tuning(config)
    stop_event = threading.Event()

    def _request_stop(signum, _frame):
        print(f"\n[server] signal {signum}; shutting down", flush=True)
        stop_event.set()

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)
    run_id = time.strftime("%Y%m%d-%H%M%S")

    pipeline = Pipeline(
        max_speed=float(config["max_speed"]),
        max_steer=float(config["max_steer"]),
        speed_limit=float(config["speed_limit"]),
        camera=config.get("camera"),
        lane=config.get("lane"),
        policy=config.get("policy"),
        safety=config.get("safety"),
        obstacle=config.get("obstacle"),
        avoidance=config.get("avoidance"),
        following=config.get("following"),
        radar=config.get("radar"),
    )
    mode = "manual" if args.manual else str(config.get("start_mode", "auto"))
    teleop = TeleopState(
        max_speed=pipeline.max_speed,
        max_steer=pipeline.max_steer,
        start_speed=args.speed,
        start_steer=args.steer,
        mode=mode,
    )
    teleop.start_reader(stop_event)
    injector = FaultInjector(fault_config(config, args))
    track = Track.load()
    evaluator = TrackEvaluator(track)
    logger = RunLogger(BASE_DIR / config["artifacts_dir"], run_id, evaluator=evaluator)

    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((args.host, args.port))
    listener.listen(1)
    listener.settimeout(0.5)

    print(
        f"[server] listening on {args.host}:{args.port} run={run_id} "
        f"speed_limit={pipeline.max_speed} display={args.display}",
        flush=True,
    )
    print(f"[server] track={track.name} lap={track.length:.1f} m "
          f"mode={mode}", flush=True)
    if injector.config.mode != "none":
        print(f"[fault] {injector.describe()}", flush=True)
    print(f"[server] initial teleop: {teleop.describe()}", flush=True)

    try:
        while not stop_event.is_set():
            try:
                conn, addr = listener.accept()
            except socket.timeout:
                continue
            try:
                handle_client(conn, addr, args, config, pipeline, teleop,
                              logger, evaluator, injector, stop_event, run_id)
            except (ProtocolError, ConnectionError, OSError, socket.timeout) as exc:
                print(f"[server] handshake failed: {exc}", flush=True)
            finally:
                conn.close()
    except KeyboardInterrupt:
        print("\n[server] interrupted", flush=True)
        stop_event.set()
    finally:
        listener.close()
        logger.close()
        cv2.destroyAllWindows()
        print("[server] stopped", flush=True)


if __name__ == "__main__":
    main()
