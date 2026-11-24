import importlib.util
import socket
import struct
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "server" / "src"))

import protocol  # noqa: E402


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class ProtocolTests(unittest.TestCase):
    def test_roundtrip(self):
        left, right = socket.socketpair()
        try:
            header = {"v": 1.5, "note": "测试"}
            protocol.send_message(left, protocol.FRAME, 42, header, b"\xff\xd8jpeg")
            msg = protocol.recv_message(right, timeout=1.0)
            self.assertEqual(msg.msg_type, protocol.FRAME)
            self.assertEqual(msg.seq, 42)
            self.assertEqual(msg.header, header)
            self.assertEqual(msg.payload, b"\xff\xd8jpeg")
        finally:
            left.close()
            right.close()

    def test_bad_magic(self):
        left, right = socket.socketpair()
        try:
            left.sendall(struct.pack("!4sHHIII", b"BAD!", 1, protocol.FRAME, 1, 0, 0))
            with self.assertRaises(protocol.ProtocolError):
                protocol.recv_message(right, timeout=1.0)
        finally:
            left.close()
            right.close()

    def test_version_mismatch(self):
        left, right = socket.socketpair()
        try:
            left.sendall(struct.pack("!4sHHIII", protocol.MAGIC, 99, protocol.FRAME, 1, 0, 0))
            with self.assertRaises(protocol.ProtocolError):
                protocol.recv_message(right, timeout=1.0)
        finally:
            left.close()
            right.close()

    def test_oversized_header(self):
        with self.assertRaises(protocol.ProtocolError):
            protocol.pack_message(protocol.FRAME, 1, {"x": "a" * (protocol.MAX_HEADER + 1)})

    def test_client_server_protocol_parity(self):
        client = load_module(
            "client_protocol",
            ROOT / "client" / "controllers" / "autopilot" / "protocol.py",
        )
        header = {"seq": 7, "v": 2.0, "note": "parity"}
        payload = b"abc"
        self.assertEqual(client.MAGIC, protocol.MAGIC)
        self.assertEqual(client.VERSION, protocol.VERSION)
        self.assertEqual(
            client.pack_message(client.FRAME, 7, header, payload),
            protocol.pack_message(protocol.FRAME, 7, header, payload),
        )


if __name__ == "__main__":
    unittest.main()
