"""End-to-end: Python host tools <-> REAL bridge router <-> REAL robot link session.

The harness binary (tests/native/harness/link_harness.cpp, built by
tools/run_tests.sh into build/native/jrs_link_harness) links the actual
portable firmware code from bridge/src/core and main/core and speaks the
bridge's USB-serial protocol on stdin/stdout. Only the BLE radio and the
robot's motors/IMU are faked. These tests therefore exercise the exact
message handling that will run on the Core2 and the robot.
"""

from __future__ import annotations

import os
import subprocess
import threading
import time
import unittest
from pathlib import Path

from jrs.client import Robot
from jrs.errors import RobotError
from jrs.protocol import BridgeLinkState, Status
from jrs.schema import default_schema
from jrs.transport.serial_bridge import SerialBridgeTransport

REPO = Path(__file__).resolve().parents[2]
HARNESS = Path(os.environ.get("JRS_LINK_HARNESS", REPO / "build" / "native" / "jrs_link_harness"))


class PipeSerial:
    """A ``serial.Serial`` stand-in backed by the harness subprocess's stdin/stdout."""

    def __init__(self, cmd: list[str]) -> None:
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self._buf = bytearray()
        self._cv = threading.Condition()
        self._eof = False
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self) -> None:
        assert self.proc.stdout is not None
        fd = self.proc.stdout.fileno()
        while True:
            try:
                data = os.read(fd, 4096)
            except OSError:
                data = b""
            with self._cv:
                if not data:
                    self._eof = True
                    self._cv.notify_all()
                    return
                self._buf += data
                self._cv.notify_all()

    @property
    def in_waiting(self) -> int:
        with self._cv:
            return len(self._buf)

    def read(self, size: int = 1) -> bytes:
        with self._cv:
            if not self._buf and not self._eof:
                self._cv.wait(0.05)
            data = bytes(self._buf[:size])
            del self._buf[:size]
            return data

    def write(self, data: bytes) -> int:
        assert self.proc.stdin is not None
        self.proc.stdin.write(data)
        return len(data)

    def close(self) -> None:
        try:
            if self.proc.stdin is not None:
                self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


@unittest.skipUnless(HARNESS.exists(), f"{HARNESS} not built (run tools/run_tests.sh)")
class EndToEndHarnessTest(unittest.TestCase):
    def setUp(self) -> None:
        self.serial: PipeSerial | None = None

        def factory(port: str, baud: int) -> PipeSerial:
            self.serial = PipeSerial([str(HARNESS)])
            return self.serial

        self.robot = Robot(SerialBridgeTransport("harness", timeout=3.0, serial_factory=factory),
                           schema_cache=None)

    def tearDown(self) -> None:
        self.robot.close()

    # ---- identity / plumbing -------------------------------------------------------
    def test_info_matches_local_schema_and_real_param_registry(self) -> None:
        info = self.robot.info()
        self.assertEqual(info.protocol_version, 1)
        self.assertEqual(info.schema_hash, default_schema().hash)
        self.assertEqual(info.sample_size, 130)
        self.assertEqual(info.link_mtu, 517)
        self.assertGreaterEqual(info.param_count, 30)
        self.assertLess(self.robot.ping(), 1.0)

    def test_bridge_status_reports_connected_robot(self) -> None:
        st = self.robot.bridge_status()
        self.assertEqual(st.state, BridgeLinkState.CONNECTED)
        self.assertEqual(st.mtu, 517)
        self.assertEqual(st.robot_name, "JRS-1A2B")

    # ---- params: the real firmware registry ----------------------------------------
    def test_param_defaults_equal_historic_config_constants(self) -> None:
        values = self.robot.param_values()
        expected = {  # main/config.h values at commit 2e91657
            "nd.kp": 1.0, "nd.ki": 0.1, "nd.kd": 1.5, "nd.out_limit": 0.8, "nd.i_limit": 0.3,
            "nd.min_sens": 0.2, "nd.max_arm_offset": 0.5, "nd.tip_l": -5.45, "nd.tip_r": -1.05,
            "nd.bal_l": -3.45, "nd.bal_r": -3.45, "nd.ramp_ms": 8000, "nd.ramp_gate_deg": 15.0,
            "nd.settle_ms": 800, "nd.tip_timeout_ms": 8000, "nd.engage_deg": 60.0,
            "nd.confirm_count": 10, "nd.lost_deg": 30.0, "nd.exit_ms": 1200,
            "nd.offset_l": 0.0, "nd.offset_r": 0.0, "drive.expo": 0.7, "drive.slow_scale": 0.30,
            "drive.smoothing": 0.50, "link.lease_ms": 500,
        }
        for name, want in expected.items():
            self.assertIn(name, values)
            self.assertAlmostEqual(values[name], want, places=4, msg=name)
        self.assertAlmostEqual(values["nd.setpoint_rad"], -1.5708, places=3)

    def test_param_set_is_clamped_and_recorded(self) -> None:
        p = self.robot.set_param("nd.kp", 1.25)
        self.assertAlmostEqual(p.value, 1.25, places=5)
        hi = self.robot.set_param("nd.kp", 1e6)
        self.assertAlmostEqual(hi.value, hi.max, places=5)
        names = [e.get("text") for e in self.robot.events() if e["name"] == "param_set"]
        self.assertIn("nd.kp", names)

    # ---- streams ----------------------------------------------------------------------
    def test_live_stream_is_gap_free_at_100hz(self) -> None:
        samples = [r for r in self.robot.stream(1.5, divider=1) if r["type"] == "sample"]
        self.assertGreater(len(samples), 80)
        seqs = [s["seq"] for s in samples]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))
        self.assertTrue(all(s["mode"] == "idle" for s in samples))

    def test_divider_streams_every_nth_sample(self) -> None:
        samples = [r for r in self.robot.stream(1.0, divider=4) if r["type"] == "sample"]
        self.assertGreater(len(samples), 10)
        self.assertTrue(all(s["seq"] % 4 == 0 for s in samples))

    def test_dump_downloads_ring(self) -> None:
        time.sleep(1.2)
        samples = self.robot.download()
        self.assertGreater(len(samples), 100)
        seqs = [s["seq"] for s in samples]
        self.assertEqual(seqs, sorted(seqs))
        self.assertEqual(seqs[0], 1)

    def test_mark_lands_in_event_log(self) -> None:
        self.robot.mark("trial 7 start", code=7)
        marks = [e for e in self.robot.events() if e["name"] == "mark"]
        self.assertTrue(any(e.get("text") == "trial 7 start" for e in marks))

    # ---- control lease / safety -------------------------------------------------------
    def test_balance_under_lease_then_clean_stop(self) -> None:
        with self.robot.lease(hz=10):
            self.robot.balance_start()
            self.assertEqual(self.robot.wait_for_mode("nd_balancing", timeout=3.0), "nd_balancing")
            time.sleep(0.6)  # longer than the lease timeout: heartbeats must keep it alive
            recs = [r for r in self.robot.stream(0.5, divider=1) if r["type"] == "sample"]
            self.assertTrue(recs)
            self.assertTrue(all(r["mode"] == "nd_balancing" for r in recs))
            self.assertTrue(all("link_control" in r["flags"] for r in recs))
            self.robot.balance_stop()
            self.assertEqual(self.robot.wait_for_mode("idle", timeout=3.0), "idle")

    def test_lease_timeout_aborts_balance(self) -> None:
        # Watch the live stream: without heartbeats the robot balances for only
        # ~link.lease_ms, shorter than the 1 Hz STATUS that wait_for_mode() falls back on.
        modes: list[str] = []
        started_at = None
        for r in self.robot.stream(3.0, divider=1):
            if r["type"] != "sample":
                continue
            if started_at is None:
                self.robot.balance_start()  # takes the lease; no heartbeats follow
                started_at = r["t_ms"]
            modes.append(r["mode"])
            if "nd_balancing" in modes and r["mode"] == "idle":
                break
        self.assertIn("nd_balancing", modes)
        self.assertEqual(modes[-1], "idle")
        balancing = modes.count("nd_balancing")
        self.assertTrue(30 <= balancing <= 90, f"balanced for {balancing} samples; lease is 500 ms")
        names = [e["name"] for e in self.robot.events()]
        self.assertIn("lease_timeout", names)

    def test_estop_latches_and_blocks_motion(self) -> None:
        self.robot.estop()
        self.assertEqual(self.robot.wait_for_mode("estop", timeout=3.0), "estop")
        with self.assertRaises(RobotError) as ctx:
            self.robot.balance_start()
        self.assertEqual(ctx.exception.status, Status.ESTOPPED)
        keeper = self.robot.lease(hz=10, release=False).start()
        try:
            self.assertTrue(keeper.estopped.wait(2.0), "heartbeats were not rejected with ST_ESTOPPED")
        finally:
            keeper.stop()
        self.robot.clear_estop()
        self.assertEqual(self.robot.wait_for_mode("idle", timeout=3.0), "idle")
        names = [e["name"] for e in self.robot.events()]
        self.assertEqual(names.count("estop"), 1)
        self.assertIn("estop_clear", names)


if __name__ == "__main__":
    unittest.main()
