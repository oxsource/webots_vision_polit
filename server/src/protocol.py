"""Length-prefixed TCP protocol shared by the Webots client and the server.

Frame layout (all integers big-endian):

    magic        4s   b"VAW1"
    version      H    1
    type         H    1=hello, 2=frame, 3=control, 4=reset, 5=error, 6=hello_ack
    seq          I
    header_len   I    JSON (UTF-8)
    payload_len  I    binary payload (one or more JPEGs for frames)

Keep this file in sync with client/controllers/autopilot/protocol.py.
"""

from __future__ import annotations

import json
import socket
import struct
from dataclasses import dataclass
from typing import Any

MAGIC = b"VAW1"
VERSION = 1

HELLO = 1
FRAME = 2
CONTROL = 3
RESET = 4
ERROR = 5
HELLO_ACK = 6

HEADER_STRUCT = struct.Struct("!4sHHIII")
MAX_HEADER = 64 * 1024
MAX_PAYLOAD = 8 * 1024 * 1024


class ProtocolError(Exception):
    """Raised when a peer sends a malformed or incompatible message."""


@dataclass
class Message:
    msg_type: int
    seq: int
    header: dict[str, Any]
    payload: bytes


def pack_message(msg_type: int, seq: int, header: dict[str, Any], payload: bytes = b"") -> bytes:
    header_bytes = json.dumps(header, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    if len(header_bytes) > MAX_HEADER:
        raise ProtocolError(f"header too large: {len(header_bytes)}")
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(f"payload too large: {len(payload)}")
    prefix = HEADER_STRUCT.pack(MAGIC, VERSION, msg_type, seq & 0xFFFFFFFF, len(header_bytes), len(payload))
    return prefix + header_bytes + payload


def send_message(sock: socket.socket, msg_type: int, seq: int, header: dict[str, Any], payload: bytes = b"") -> None:
    sock.sendall(pack_message(msg_type, seq, header, payload))


def _recv_exact(sock: socket.socket, size: int) -> bytes:
    chunks = []
    remaining = size
    while remaining:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("peer closed the connection")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def recv_message(sock: socket.socket, timeout: float | None = None) -> Message:
    if timeout is not None:
        sock.settimeout(timeout)

    raw = _recv_exact(sock, HEADER_STRUCT.size)
    magic, version, msg_type, seq, header_len, payload_len = HEADER_STRUCT.unpack(raw)

    if magic != MAGIC:
        raise ProtocolError(f"bad magic: {magic!r}")
    if version != VERSION:
        raise ProtocolError(f"unsupported version: {version}")
    if header_len > MAX_HEADER:
        raise ProtocolError(f"header too large: {header_len}")
    if payload_len > MAX_PAYLOAD:
        raise ProtocolError(f"payload too large: {payload_len}")

    header_bytes = _recv_exact(sock, header_len) if header_len else b""
    payload = _recv_exact(sock, payload_len) if payload_len else b""
    try:
        header = json.loads(header_bytes.decode("utf-8")) if header_bytes else {}
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ProtocolError(f"bad JSON header: {exc}") from exc
    if not isinstance(header, dict):
        raise ProtocolError("header must be a JSON object")
    return Message(msg_type=msg_type, seq=seq, header=header, payload=payload)
