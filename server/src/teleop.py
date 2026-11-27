"""Line-based teleop from the server terminal.

M1 has two driving modes:
    auto    lane detection + Pure Pursuit; speed commands set cruise speed
    manual  use ``steer``/``speed`` directly (debug/takeover)

Commands:
    start | stop | auto | manual | speed <m/s> | steer <rad> | status | help | q
"""

from __future__ import annotations

import sys
import threading

from pipeline import TeleopCommand
from common.safety import clamp


class TeleopState:
    def __init__(self, max_speed: float, max_steer: float, start_speed: float,
                 start_steer: float, mode: str = "auto") -> None:
        self._lock = threading.Lock()
        self._max_speed = max_speed
        self._max_steer = max_steer
        self._speed = clamp(start_speed, 0.0, max_speed)
        self._steer = clamp(start_steer, -max_steer, max_steer)
        self._brake = 0.0 if self._speed > 0.0 else 1.0
        self._mode = mode if mode in ("auto", "manual") else "auto"

    def snapshot(self) -> TeleopCommand:
        with self._lock:
            return TeleopCommand(speed=self._speed, steer=self._steer,
                                 brake=self._brake, source="teleop",
                                 mode=self._mode)

    def set_speed(self, speed: float) -> None:
        with self._lock:
            self._speed = clamp(speed, 0.0, self._max_speed)
            self._brake = 0.0 if self._speed > 0.0 else 1.0

    def set_steer(self, steer: float) -> None:
        with self._lock:
            self._steer = clamp(steer, -self._max_steer, self._max_steer)

    def set_mode(self, mode: str) -> None:
        with self._lock:
            self._mode = mode

    def stop(self) -> None:
        with self._lock:
            self._speed = 0.0
            self._steer = 0.0
            self._brake = 1.0

    def describe(self) -> str:
        with self._lock:
            return (f"mode={self._mode} speed={self._speed:.2f} m/s "
                    f"steer={self._steer:+.3f} rad brake={self._brake:.2f}")

    def start_reader(self, stop_event: threading.Event) -> threading.Thread | None:
        if not sys.stdin.isatty():
            print("[teleop] stdin is not a TTY; interactive teleop disabled")
            return None
        thread = threading.Thread(target=self._read_loop, args=(stop_event,),
                                  name="teleop", daemon=True)
        thread.start()
        return thread

    def _read_loop(self, stop_event: threading.Event) -> None:
        print("[teleop] commands: start | stop | auto | manual | speed <m/s> | "
              "steer <rad> | status | help | q")
        while not stop_event.is_set():
            line = sys.stdin.readline()
            if not line:
                return
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            try:
                if cmd == "start":
                    self.set_speed(3.0)
                    print(f"[teleop] {self.describe()}")
                elif cmd == "stop":
                    self.stop()
                    print(f"[teleop] {self.describe()}")
                elif cmd == "auto":
                    self.set_mode("auto")
                    print(f"[teleop] {self.describe()}")
                elif cmd == "manual":
                    self.set_mode("manual")
                    print(f"[teleop] {self.describe()}")
                elif cmd == "speed" and len(parts) == 2:
                    self.set_speed(float(parts[1]))
                    print(f"[teleop] {self.describe()}")
                elif cmd == "steer" and len(parts) == 2:
                    self.set_steer(float(parts[1]))
                    print(f"[teleop] {self.describe()}")
                    if self._mode != "manual":
                        print("[teleop] steer is applied in manual mode only")
                elif cmd == "status":
                    print(f"[teleop] {self.describe()}")
                elif cmd == "help":
                    print("[teleop] start | stop | auto | manual | speed <m/s> | "
                          "steer <rad> | status | q")
                elif cmd in ("q", "quit"):
                    self.stop()
                    print("[teleop] quitting")
                    stop_event.set()
                    return
                else:
                    print("[teleop] unknown command; type 'help'")
            except ValueError:
                print("[teleop] value must be a number")
