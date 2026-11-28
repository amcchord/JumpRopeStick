"""SerialBridgeTransport: with a fake serial port (no pyserial), and over a pty with real pyserial."""

from __future__ import annotations

import json
import os
import sys
import threading
import unittest

from helpers import pyserial_python, run_cli, threads_settle, wait_until

import jrs
from jrs.errors import LinkError
from jrs.framing import FrameDecoder, encode_frame
from jrs.protocol import BridgeLinkState
from jrs.schema import SchemaCache
from jrs.sim import FakeBridge, SimRobot
from jrs.transport.ports import list_ports
from jrs.transport.serial_bridge import SerialBridgeTransport, is_pty


class FakeSerial:
    """Byte pipe: host writes go through a FrameDecoder into the fake bridge; bridge output is framed back."""

    def __init__(self, robot: SimRobot, garbage: bytes = b"") -> None:
        self._buf = bytearray(garbage)
        self._cv = threading.Condition()
        self._dec = FrameDecoder()
        self.closed = False
        self.fail_reads = False
        self.bridge = FakeBridge(robot, self._push, status_period=0.5)
        self.bridge.start()
        self.bridge.connect()

    def _push(self, msg: bytes) -> None:
        with self._cv:
            self._buf += encode_frame(msg)
            self._cv.notify_all()

    @property
    def in_waiting(self) -> int:
        return len(self._buf)

    def read(self, size: int = 1) -> bytes:
        with self._cv:
            if self.fail_reads:
                raise OSError("device not configured")
            if not self._buf:
                self._cv.wait(0.05)
            out = bytes(self._buf[:size])
            del self._buf[:size]
            return out

    def write(self, data: bytes) -> int:
        for msg in self._dec.feed(data):
            self.bridge.from_host(msg)
        return len(data)

    def close(self) -> None:
        self.closed = True
        self.bridge.close()


class FakeSerialTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimRobot(prefill_s=1.0)
        self.port = FakeSerial(self.sim, garbage=b"ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)\x00\xff\xfe")
        self.t = SerialBridgeTransport("fake", serial_factory=lambda port, baud: self.port)
        self.robot = jrs.Robot(self.t, schema_cache=SchemaCache(None))
        self.addCleanup(self._close)

    def _close(self) -> None:
        self.robot.close()
        self.sim.close()
        threads_settle()

    def test_request_stream_bridge(self) -> None:
        self.assertEqual(self.robot.info().name, "JRS-51A0")
        self.assertGreaterEqual(self.t.decoder.crc_errors, 1)  # boot garbage discarded
        samples = [r for r in self.robot.stream(0.6) if r["type"] == "sample"]
        self.assertGreater(len(samples), 30)
        st = self.robot.bridge_status()
        self.assertEqual(st.state, BridgeLinkState.CONNECTED)
        self.assertTrue(wait_until(lambda: self.t.bridge_status is not None, 2))
        self.assertEqual(self.t.mtu, 517)
        stats = self.t.stats()
        self.assertGreater(stats["frames"], 10)

    def test_read_failure_closes_link(self) -> None:
        self.robot.info()
        self.port.fail_reads = True
        self.assertTrue(wait_until(lambda: self.t.router.closed_error is not None, 2))
        with self.assertRaises(LinkError):
            self.robot.info()


class PortsTest(unittest.TestCase):
    def test_list_ports_and_pty_detection(self) -> None:
        self.assertIsInstance(list_ports(), list)
        self.assertTrue(is_pty("/dev/ttys004"))
        self.assertTrue(is_pty("/dev/pts/3"))
        self.assertFalse(is_pty("/dev/cu.usbserial-0001"))


@unittest.skipUnless(os.name == "posix", "pty needs POSIX")
class PtyEndToEndTest(unittest.TestCase):
    """The real SerialBridgeTransport + pyserial against the fake bridge on a pseudo-terminal."""

    def setUp(self) -> None:
        self.python = pyserial_python()
        if self.python is None:
            self.skipTest("pyserial not available (install it or use PlatformIO's python)")
        from jrs.sim.pty_server import PtyBridgeServer

        self.sim = SimRobot(prefill_s=1.0)
        self.server = PtyBridgeServer(self.sim).start()
        self.addCleanup(self._close)

    def _close(self) -> None:
        self.server.close()
        self.sim.close()
        threads_settle()

    def test_cli_over_pty(self) -> None:
        r = run_cli("info", "--via", "ble", "--port", self.server.path, "--json", python=self.python, timeout=30)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout)["name"], "JRS-51A0")
        r = run_cli("stream", "--via", "ble", "--port", self.server.path, "--seconds", "0.5", python=self.python)
        self.assertEqual(r.returncode, 0, r.stderr)
        lines = [json.loads(x) for x in r.stdout.splitlines()]
        self.assertGreater(sum(1 for x in lines if x["type"] == "sample"), 20)
        r = run_cli("bridge", "scan", "--via", "ble", "--port", self.server.path, "--json", python=self.python)
        self.assertEqual(json.loads(r.stdout)[0]["name"], "JRS-51A0", r.stderr)

    @unittest.skipIf(sys.version_info < (3, 10), "py3.10+")
    def test_in_process_if_pyserial_here(self) -> None:
        try:
            import serial  # type: ignore[import-not-found]  # noqa: F401
        except ImportError:
            self.skipTest("pyserial not importable in this interpreter")
        robot = jrs.Robot.connect("ble", port=self.server.path)
        try:
            self.assertEqual(robot.info().name, "JRS-51A0")
        finally:
            robot.close()


if __name__ == "__main__":
    unittest.main()
