"""Webots thin client for the vision autopilot link.

Responsibilities:
  * sample the four cameras at 20 Hz and encode JPEGs
  * send frames + chassis state to the server over TCP
  * apply returned (steer, speed, brake) through vehicle.Driver
  * clamp/rate-limit commands and fail safe when the link is lost

No perception or planning here; those live in server/.
"""

from __future__ import annotations

import json
import os
import select
import socket
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from vehicle import Driver

from protocol import (CONTROL, ERROR, FRAME, HELLO, HELLO_ACK, VERSION,
                      Message, ProtocolError, recv_message, send_message)
from units import kmh_to_mps, mps_to_kmh

BASE_DIR = Path(__file__).resolve().parents[2]
CONFIG_PATH = BASE_DIR / "config" / "client.json"

DEFAULTS = {
    "server": {
        "host": "127.0.0.1",
        "port": 8765,
        "connect_timeout_s": 1.0,
        "retry_interval_s": 1.0,
        "handshake_timeout_s": 2.0,
    },
    "control": {
        "hz": 20,
        "jpeg_quality": 80,
        "reply_timeout_s": 0.25,
        "stop_after_s": 1.0,
        "max_speed": 8.0,
        "max_steer": 0.6,
        "speed_rate_mps2": 3.0,
        "steer_rate_rad_s": 2.0,
    },
    "devices": {
        "camera": "camera",
        "gps": "gps",
        "inertial_unit": "inertial unit",
        "gyro": "gyro",
    },
    # Four cameras share one rig: a long-range front camera for the lane
    # detector, plus wide, short-range side/rear cameras for the ground BEV.
    # `mount` is in the vehicle frame with z measured from the road surface.
    "cameras": [
        {"name": "front", "device": "camera", "mount": [3.2, 0.0, 1.3],
         "yaw": 0.0, "pitch": 0.20},
        {"name": "left", "device": "camera_left", "mount": [1.35, 0.9, 1.3],
         "yaw": 1.5708, "pitch": 0.70},
        {"name": "right", "device": "camera_right", "mount": [1.35, -0.9, 1.3],
         "yaw": -1.5708, "pitch": 0.70},
        {"name": "rear", "device": "camera_rear", "mount": [-0.45, 0.0, 1.3],
         "yaw": 3.14159, "pitch": 0.60},
    ],
    "track": "stadium_v1",
}


def merged_config() -> dict:
    config = json.loads(json.dumps(DEFAULTS))
    if CONFIG_PATH.exists():
        user = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        for section, values in user.items():
            if isinstance(values, dict) and isinstance(config.get(section), dict):
                config[section].update(values)
            else:
                config[section] = values
    return config


@dataclass
class Command:
    speed: float = 0.0
    steer: float = 0.0
    brake: float = 1.0
    mode: str = "stop"


STOP = Command()


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def rate_limit(previous: float, target: float, max_delta: float) -> float:
    return previous + clamp(target - previous, -max_delta, max_delta)


def parse_control(header: dict) -> Command:
    return Command(
        speed=float(header.get("speed", 0.0)),
        steer=float(header.get("steer", 0.0)),
        brake=float(header.get("brake", 1.0)),
        mode=str(header.get("mode", "stop")),
    )


def safe_command(now: float, last_ok: float, last_cmd: Command,
                 reply_timeout: float, stop_after: float) -> Command:
    """Return the command to execute, ramping to a stop when replies are late."""
    if last_ok <= 0.0:
        return STOP
    age = now - last_ok
    if age <= reply_timeout:
        return last_cmd
    if age >= stop_after:
        # Keep the last steering angle while braking. Centring the wheel during
        # a transient stall on a curve makes the car drive straight off track.
        return Command(
            speed=0.0,
            steer=last_cmd.steer,
            brake=1.0,
            mode="stop",
        )
    fade = 1.0 - (age - reply_timeout) / max(stop_after - reply_timeout, 1e-6)
    return Command(
        speed=last_cmd.speed * fade,
        steer=last_cmd.steer,
        brake=max(last_cmd.brake, 1.0 - fade),
        mode="degraded",
    )


def wait_for_control(sock: socket.socket, seq: int,
                     timeout: float) -> Message | None:
    """Wait for one complete control message without consuming partial data.

    A server stall can make a reply arrive after the normal control period.
    We use select() for the wait, then allow a larger read timeout for the
    already-started message. Stale replies from an earlier frame are dropped.
    """
    deadline = time.monotonic() + max(timeout, 0.0)
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return None
        ready, _, _ = select.select([sock], [], [], remaining)
        if not ready:
            return None
        msg = recv_message(sock, timeout=max(0.5, remaining))
        if msg.msg_type == ERROR:
            raise RuntimeError(msg.header.get("message", "server error"))
        if msg.msg_type == CONTROL and msg.seq == seq:
            return msg
        # Drop a late/older control and continue waiting for this frame.


def connect_and_handshake(config: dict, hello: dict) -> socket.socket:
    server = config["server"]
    control = config["control"]
    sock = socket.create_connection(
        (server["host"], int(server["port"])),
        timeout=float(server["connect_timeout_s"]),
    )
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    try:
        send_message(sock, HELLO, 0, hello)
        reply = recv_message(sock, timeout=float(server["handshake_timeout_s"]))
        if reply.msg_type != HELLO_ACK or not reply.header.get("ok"):
            raise ProtocolError(f"handshake rejected: {reply.header}")
        sock.settimeout(float(control["reply_timeout_s"]))
        print(
            f"[client] connected: run={reply.header.get('run_id')} "
            f"speed_limit={reply.header.get('speed_limit')}",
            flush=True,
        )
        return sock
    except Exception:
        sock.close()
        raise


def enable_optional(driver: Driver, name: str, period_ms: int):
    device = driver.getDevice(name)
    if device is None:
        print(f"[client] optional device missing: {name}", flush=True)
        return None
    device.enable(period_ms)
    return device


def encode_camera(spec: dict, quality: int) -> bytes | None:
    """Grab one Webots frame and return a JPEG, or None on a bad image."""
    width, height = spec["w"], spec["h"]
    raw = spec["device"].getImage()
    if raw is None or len(raw) != width * height * 4:
        return None
    bgra = np.frombuffer(raw, np.uint8).reshape(height, width, 4)
    ok, jpg = cv2.imencode(
        ".jpg", bgra[..., :3],
        [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return jpg.tobytes() if ok else None


def main() -> None:
    config = merged_config()
    control_cfg = config["control"]
    hz = float(control_cfg["hz"])
    period_s = 1.0 / hz
    reply_timeout = float(control_cfg["reply_timeout_s"])
    stop_after = float(control_cfg["stop_after_s"])
    max_speed = float(control_cfg["max_speed"])
    max_steer = float(control_cfg["max_steer"])
    speed_rate = float(control_cfg["speed_rate_mps2"])
    steer_rate = float(control_cfg["steer_rate_rad_s"])
    jpeg_quality = int(control_cfg["jpeg_quality"])

    driver = Driver()
    timestep_ms = int(driver.getBasicTimeStep())
    period_ms = max(timestep_ms, int(round(1000.0 / hz)))
    steps_per_control = max(1, int(round(period_ms / timestep_ms)))
    dt = steps_per_control * timestep_ms / 1000.0

    camera_specs: list[dict] = []
    for item in config.get("cameras") or []:
        name = str(item.get("name", "camera"))
        device_name = str(item.get("device", name))
        device = driver.getDevice(device_name)
        if device is None:
            if name == "front":
                raise RuntimeError(f"camera device not found: {device_name}")
            print(f"[client] optional camera missing: {device_name}", flush=True)
            continue
        device.enable(period_ms)
        try:
            cam_fov = float(device.getFov())
        except Exception:
            cam_fov = 1.2
        mount = item.get("mount") or [3.2, 0.0, 1.3]
        camera_specs.append({
            "name": name,
            "device": device,
            "w": int(device.getWidth()),
            "h": int(device.getHeight()),
            "fov": cam_fov,
            "mount": [float(v) for v in mount],
            "yaw": float(item.get("yaw", 0.0)),
            "pitch": float(item.get("pitch", 0.2)),
        })
    if not camera_specs:
        raise RuntimeError("no camera devices found")
    front_cam = next((item for item in camera_specs if item["name"] == "front"),
                     camera_specs[0])
    camera = front_cam["device"]
    width, height = front_cam["w"], front_cam["h"]
    fov = front_cam["fov"]
    # Roadside blocks carry a `model` string; recognition is the only channel
    # that tells us "the camera actually saw this one". Without it the viewer
    # would draw scenery the car never looked at. Only the front camera has
    # Recognition nodes; the surround cameras are for the ground BEV.
    try:
        recognition = bool(camera.hasRecognition())
    except Exception:
        recognition = False
    if recognition:
        try:
            # Having the Recognition node is not enough; the device must be
            # enabled at the same period as the image or every call errors out.
            camera.recognitionEnable(period_ms)
            print("[client] camera recognition on", flush=True)
        except Exception as exc:
            recognition = False
            print(f"[client] recognition enable failed: {exc}", flush=True)
    gps = enable_optional(driver, config["devices"]["gps"], period_ms)
    radar = enable_optional(driver, config["devices"].get("radar", "radar"), period_ms)
    imu = enable_optional(driver, config["devices"]["inertial_unit"], period_ms)
    gyro = enable_optional(driver, config["devices"]["gyro"], period_ms)
    left_steer_sensor = enable_optional(
        driver, config["devices"].get("left_steer_sensor", "left_steer_sensor"), period_ms)
    right_steer_sensor = enable_optional(
        driver, config["devices"].get("right_steer_sensor", "right_steer_sensor"), period_ms)

    print(
        f"[client] cameras={len(camera_specs)} front={width}x{height} fov={fov:.2f} "
        f"basic_step={timestep_ms}ms control={dt * 1000:.0f}ms ({steps_per_control} steps)",
        flush=True,
    )

    world = ""
    try:
        world = os.path.basename(driver.getWorldPath())
    except Exception:
        pass

    hello = {
        "proto": VERSION,
        "client": "webots-R2025a",
        "world": world,
        "track": config.get("track", "unknown"),
        "vehicle": {"wheelbase": 2.6, "max_steer": max_steer, "max_speed": max_speed},
        "camera": {"w": width, "h": height, "fov": fov, "enc": "jpeg",
                   "q": jpeg_quality},
        "cameras": [
            {
                "name": item["name"],
                "w": item["w"],
                "h": item["h"],
                "fov": item["fov"],
                "mount": item["mount"],
                "yaw": item["yaw"],
                "pitch": item["pitch"],
            }
            for item in camera_specs
        ],
        "control_hz": hz,
    }
    if radar is not None:
        try:
            hello["radar"] = {
                "min_range": float(radar.getMinRange()),
                "max_range": float(radar.getMaxRange()),
                "hfov": float(radar.getHorizontalFov()),
                "vfov": float(radar.getVerticalFov()),
            }
            print(
                f"[client] radar on: range={hello['radar']['min_range']:.1f}-"
                f"{hello['radar']['max_range']:.1f} m "
                f"hfov={hello['radar']['hfov']:.2f} rad",
                flush=True,
            )
        except Exception as exc:
            print(f"[client] radar unavailable: {exc}", flush=True)
            radar = None

    if radar is None:
        print("[client] radar off (no device)", flush=True)

    driver.setBrakeIntensity(1.0)
    driver.setCruisingSpeed(0.0)
    driver.setSteeringAngle(0.0)

    sock: socket.socket | None = None
    next_connect = 0.0
    last_ok = 0.0
    last_cmd = STOP
    last_speed_cmd = 0.0
    last_steer_cmd = 0.0
    seq = 0
    tick = 0
    bad_frames = 0
    rtt_ms = 0.0
    stat_start = time.monotonic()
    stat_ok = 0
    last_mode = None
    pending_seq: int | None = None
    pending_sent_at = 0.0

    try:
        while driver.step() != -1:
            tick += 1
            if tick % steps_per_control != 0:
                continue

            now = time.monotonic()
            if sock is None and now >= next_connect:
                try:
                    sock = connect_and_handshake(config, hello)
                    last_ok = now
                    # Do not resume the previous run's command after a reconnect;
                    # wait for the first control of the new session.
                    last_cmd = STOP
                except Exception as exc:
                    print(f"[client] connect/handshake failed: {exc}", flush=True)
                    next_connect = now + float(config["server"]["retry_interval_s"])

            if sock is not None:
                if pending_seq is None:
                    jpegs: dict[str, bytes] = {}
                    for spec in camera_specs:
                        data = encode_camera(spec, jpeg_quality)
                        if data is None:
                            if spec["name"] == "front":
                                bad_frames += 1
                                if bad_frames == 1 or bad_frames % 20 == 0:
                                    print(f"[client] bad front camera frame "
                                          f"(count={bad_frames})", flush=True)
                                break
                            continue
                        jpegs[spec["name"]] = data
                    if "front" not in jpegs:
                        # Drop this control tick; the server keeps the car
                        # stopped until a valid front frame arrives.
                        pass
                    else:
                        seq += 1
                        header = {
                            "sim_time": float(driver.getTime()),
                            "v": kmh_to_mps(float(driver.getCurrentSpeed())),
                            "steer": float(driver.getSteeringAngle()),
                            "yaw_rate": float(gyro.getValues()[2]) if gyro else 0.0,
                            "enc": "jpeg",
                        }
                        if gps is not None:
                            header["gps"] = [float(v) for v in gps.getValues()]
                        if recognition:
                            try:
                                seen = camera.getRecognitionObjects()
                                if seen:
                                    header["recognitions"] = [
                                        {"id": int(obj.getId()),
                                         "model": str(obj.getModel())}
                                        for obj in seen
                                    ]
                            except Exception:
                                pass
                        if imu is not None:
                            rpy = imu.getRollPitchYaw()
                            header["yaw"] = float(rpy[2])
                            header["roll"] = float(rpy[0])
                            header["pitch"] = float(rpy[1])
                        if gyro is not None:
                            g = gyro.getValues()
                            header["gyro"] = [float(g[0]), float(g[1]),
                                              float(g[2])]
                        if left_steer_sensor is not None and right_steer_sensor is not None:
                            header["steer_measured"] = 0.5 * (
                                float(left_steer_sensor.getValue())
                                + float(right_steer_sensor.getValue()))
                        if radar is not None:
                            try:
                                targets = radar.getTargets()
                                header["radar"] = {
                                    "targets": [
                                        [round(float(t.distance), 3),
                                         round(float(t.speed), 3),
                                         round(float(t.azimuth), 4),
                                         round(float(t.receiver_power), 1)]
                                        for t in targets[:12]
                                    ]
                                }
                            except Exception as exc:
                                header["radar"] = {
                                    "targets": [], "error": str(exc)[:60]}
                        parts: list[bytes] = []
                        camera_header: list[dict] = []
                        offset = 0
                        for spec in camera_specs:
                            data = jpegs.get(spec["name"])
                            if data is None:
                                continue
                            camera_header.append({
                                "name": spec["name"],
                                "offset": offset,
                                "length": len(data),
                                "w": spec["w"],
                                "h": spec["h"],
                                "fov": round(float(spec["fov"]), 4),
                            })
                            parts.append(data)
                            offset += len(data)
                        header["cameras"] = camera_header
                        payload = b"".join(parts)
                        try:
                            send_message(sock, FRAME, seq, header, payload)
                            pending_seq = seq
                            pending_sent_at = time.perf_counter()
                        except (ConnectionError, OSError) as exc:
                            print(f"[client] send error: {exc}", flush=True)
                            try:
                                sock.close()
                            finally:
                                sock = None
                            pending_seq = None
                            next_connect = time.monotonic() + float(
                                config["server"]["retry_interval_s"])

                if sock is not None and pending_seq is not None:
                    try:
                        msg = wait_for_control(sock, pending_seq, reply_timeout)
                        if msg is not None:
                            last_cmd = parse_control(msg.header)
                            last_ok = time.monotonic()
                            rtt_ms = (time.perf_counter() - pending_sent_at) * 1000.0
                            stat_ok += 1
                            pending_seq = None
                        elif time.monotonic() - last_ok >= stop_after:
                            print("[client] no control reply; reconnecting", flush=True)
                            try:
                                sock.close()
                            finally:
                                sock = None
                            pending_seq = None
                            next_connect = time.monotonic() + float(
                                config["server"]["retry_interval_s"])
                    except (socket.timeout, ConnectionError, ProtocolError,
                            OSError, RuntimeError) as exc:
                        print(f"[client] link error: {exc}", flush=True)
                        try:
                            sock.close()
                        finally:
                            sock = None
                        pending_seq = None
                        next_connect = time.monotonic() + float(
                            config["server"]["retry_interval_s"])

            now = time.monotonic()
            cmd = safe_command(now, last_ok, last_cmd, reply_timeout, stop_after)
            if cmd.mode != last_mode:
                print(f"[client] mode -> {cmd.mode}", flush=True)
                last_mode = cmd.mode

            target_speed = clamp(cmd.speed, 0.0, max_speed)
            target_steer = clamp(cmd.steer, -max_steer, max_steer)
            last_speed_cmd = rate_limit(last_speed_cmd, target_speed, speed_rate * dt)
            last_steer_cmd = rate_limit(last_steer_cmd, target_steer, steer_rate * dt)
            driver.setCruisingSpeed(mps_to_kmh(last_speed_cmd))
            driver.setSteeringAngle(last_steer_cmd)
            driver.setBrakeIntensity(clamp(cmd.brake, 0.0, 1.0))

            if now - stat_start >= 1.0:
                fps = stat_ok / (now - stat_start)
                print(
                    f"[client] seq={seq} link={'up' if sock else 'down'} "
                    f"fps={fps:4.1f} rtt={rtt_ms:5.1f}ms "
                    f"v={kmh_to_mps(float(driver.getCurrentSpeed())):5.2f} "
                    f"cmd=({last_speed_cmd:4.2f} m/s, {last_steer_cmd:+.3f} rad) "
                    f"mode={cmd.mode}",
                    flush=True,
                )
                stat_start = now
                stat_ok = 0
    finally:
        driver.setBrakeIntensity(1.0)
        driver.setCruisingSpeed(0.0)
        if sock is not None:
            sock.close()


if __name__ == "__main__":
    main()
