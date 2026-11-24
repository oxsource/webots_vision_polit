#!/usr/bin/env python3
"""M0 TCP passthrough server for the Webots vision autopilot demo.

Run from anywhere:
    python3 server/src/main.py --speed 0

Then open client/worlds/track.wbt in Webots. The server receives JPEG frames,
returns teleop commands, writes artifacts/run_<id>/latest.jpg + control.jsonl.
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

from logger import RunLogger
from pipeline import Control, Pipeline
from protocol import (CONTROL, ERROR, FRAME, HELLO, HELLO_ACK, VERSION,
                      ProtocolError, recv_message, send_message)
from teleop import TeleopState

BASE_DIR = Path(__file__).resolve().parents[1]
CONFIG_PATH = BASE_DIR / "config.json"


def load_config() -> dict:
    config = {
        "host": "127.0.0.1",
        "port": 8765,
        "max_speed": 15.0,
        "speed_limit": 8.0,
        "max_steer": 0.6,
        "start_speed": 0.0,
        "display": False,
        "save_preview": True,
        "preview_every": 5,
        "artifacts_dir": "artifacts",
    }
    if CONFIG_PATH.exists():
        config.update(json.loads(CONFIG_PATH.read_text(encoding="utf-8")))
    return config


def parse_args(config: dict) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Webots vision autopilot M0 server")
    parser.add_argument("--host", default=config["host"])
    parser.add_argument("--port", type=int, default=config["port"])
    parser.add_argument("--speed", type=float, default=config["start_speed"],
                        help="initial teleop speed (m/s)")
    parser.add_argument("--steer", type=float, default=0.0,
                        help="initial teleop steering angle (rad, positive=right)")
    parser.add_argument("--display", action="store_true", default=config["display"],
                        help="show the incoming camera stream with OpenCV")
    parser.add_argument("--no-preview", action="store_true",
                        help="do not write latest.jpg")
    return parser.parse_args()


def handshake(conn: socket.socket, run_id: str, speed_limit: float) -> dict:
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
        f"camera={camera.get('w')}x{camera.get('h')} "
        f"vehicle={hello.header.get('vehicle')}",
        flush=True,
    )
    send_message(conn, HELLO_ACK, 0, {
        "ok": True,
        "proto": VERSION,
        "run_id": run_id,
        "speed_limit": speed_limit,
        "mode": "auto",
    })
    return hello.header


def annotate(frame: np.ndarray, control: Control, latency_ms: float) -> np.ndarray:
    vis = frame.copy()
    lines = [
        f"v={float(control.debug.get('client_v', 0.0)):5.1f} m/s",
        f"cmd speed={control.speed:4.1f} steer={control.steer:+.2f}",
        f"mode={control.mode} latency={latency_ms:5.1f} ms",
    ]
    for i, text in enumerate(lines):
        cv2.putText(vis, text, (12, 28 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2, cv2.LINE_AA)
    return vis


def handle_client(conn: socket.socket, addr, args, config, pipeline: Pipeline,
                  teleop: TeleopState, logger: RunLogger, stop_event: threading.Event,
                  run_id: str) -> None:
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    client_info = handshake(conn, run_id, pipeline.max_speed)
    print(f"[server] client connected from {addr}", flush=True)

    display_enabled = args.display
    preview_every = int(config.get("preview_every", 5))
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
            frame = None
            if msg.payload:
                frame = cv2.imdecode(np.frombuffer(msg.payload, np.uint8),
                                     cv2.IMREAD_COLOR)
            control = pipeline.step(frame, msg.header, teleop.snapshot())
            control.seq = msg.seq
            send_message(conn, CONTROL, msg.seq, control.to_header())
            latency_ms = (time.perf_counter() - t0) * 1000.0

            logger.log(msg.seq, msg.header, control, latency_ms, len(msg.payload))
            if config.get("save_preview", True) and not args.no_preview:
                logger.save_preview(frame, msg.seq, preview_every)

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
                    f"cmd=({control.speed:4.2f} m/s, {control.steer:+.3f} rad) "
                    f"{control.mode}",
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
    )
    teleop = TeleopState(
        max_speed=pipeline.max_speed,
        max_steer=pipeline.max_steer,
        start_speed=args.speed,
        start_steer=args.steer,
    )
    teleop.start_reader(stop_event)
    logger = RunLogger(BASE_DIR / config["artifacts_dir"], run_id)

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
    print(f"[server] initial teleop: {teleop.describe()}", flush=True)

    try:
        while not stop_event.is_set():
            try:
                conn, addr = listener.accept()
            except socket.timeout:
                continue
            try:
                handle_client(conn, addr, args, config, pipeline, teleop,
                              logger, stop_event, run_id)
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
