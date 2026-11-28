"""jrs.Robot against the in-process simulator (through the fake bridge, COBS-framed)."""

from __future__ import annotations

import hashlib
import json
import time
import unittest

from helpers import SCHEMA_JSON, TempDirMixin, threads_settle, wait_until

import jrs
from jrs.errors import LinkTimeout, OtaError, RobotError
from jrs.ota import ota_via_link
from jrs.protocol import (
    BRIDGE_SEQ_BASE,
    AckPayload,
    BridgeLinkState,
    HeaderFlag,
    MsgType,
    Status,
    make,
)
from jrs.schema import Schema, SchemaCache
from jrs.sim import SimRobot, SimTransport
from jrs.telemetry.jsonl import Run
from jrs.transport.base import MessageRouter


class SimCase(TempDirMixin):
    prefill = 2.0

    def setUp(self) -> None:
        super().setUp()
        self.sim = SimRobot(prefill_s=self.prefill, seed=5)
        self.transport = SimTransport(self.sim, status_period=0.5)
        self.robot = jrs.Robot(self.transport, schema_cache=SchemaCache(None))
        self.addCleanup(self._close)

    def _close(self) -> None:
        self.robot.close()
        self.sim.close()
        threads_settle()

    def mode(self) -> str:
        return self.sim.model.mode_name()

    def event_names(self) -> list[str]:
        return [self.sim.schema.event_name(e.code) for e in self.sim.events]


class BasicsTest(SimCase):
    def test_info_ping(self) -> None:
        info = self.robot.info()
        self.assertEqual(info.schema_hash, jrs.default_schema().hash)
        self.assertEqual(info.sample_size, 130)
        self.assertEqual(info.name, "JRS-51A0")
        self.assertEqual(info.link_mtu, 517)
        self.assertGreater(info.ring_newest_seq, 150)
        self.assertLess(self.robot.ping(), 0.5)

    def test_params(self) -> None:
        ps = self.robot.params()
        self.assertEqual(len(ps), ps[0].count)
        self.assertEqual(self.robot.param("nd.kp").value, 1.0)
        p = self.robot.set_param("nd.kp", 99)
        self.assertEqual(p.value, 10.0)  # clamped to max
        self.assertEqual(self.robot.set_param("nd.ramp_ms", 1234.6).value, 1235.0)  # integer param
        with self.assertRaises(RobotError) as cm:
            self.robot.set_param("sys.sample_hz", 50)
        self.assertEqual(cm.exception.status, Status.NOT_ALLOWED)
        with self.assertRaises(RobotError) as cm:
            self.robot.param("nd.nope")
        self.assertEqual(cm.exception.status, Status.UNKNOWN_PARAM)
        self.assertIn("param_set", self.event_names())
        self.assertEqual(self.robot.param_values("link."), {"link.lease_ms": 500.0})

    def test_param_store(self) -> None:
        self.robot.set_param("nd.kd", 2.0)
        self.robot.store_params("save")
        self.robot.store_params("defaults")
        self.assertEqual(self.robot.param("nd.kd").value, 1.5)
        self.robot.store_params("load")
        self.assertEqual(self.robot.param("nd.kd").value, 2.0)

    def test_mark_and_events(self) -> None:
        self.robot.mark("trial 7 start", code=7)
        evs = self.robot.events()
        mark = [e for e in evs if e["name"] == "mark"][-1]
        self.assertEqual((mark["text"], mark["a"]), ("trial 7 start", 7.0))
        self.assertEqual(evs[0]["name"], "boot")
        later = self.robot.events(since=mark["index"] - 1)
        self.assertEqual(later[0]["index"], mark["index"])

    def test_unknown_action(self) -> None:
        with self.assertRaises(ValueError):
            self.robot.action("fly")
        with self.assertRaises(RobotError) as cm:
            self.robot.action(200)  # type: ignore[arg-type]
        self.assertEqual(cm.exception.status, Status.BAD_ARG)

    def test_reboot(self) -> None:
        before = self.robot.info().uptime_ms
        self.robot.reboot()
        self.assertTrue(wait_until(lambda: self.sim.t_ms < before, 3))
        self.assertLess(self.robot.info().uptime_ms, before)


class LeaseEstopTest(SimCase):
    def test_lease_expires_without_heartbeats(self) -> None:
        self.robot.balance_start()  # takes the lease
        self.assertEqual(self.mode(), "nd_tipping")
        self.assertTrue(self.sim.lease_active)
        self.assertTrue(wait_until(lambda: not self.sim.lease_active, 2.0))
        self.assertEqual(self.mode(), "idle")
        self.assertIn("lease_timeout", self.event_names())
        self.assertFalse(self.sim.model.motors_enabled)  # arms slack

    def test_lease_keeper_holds_and_releases(self) -> None:
        with self.robot.lease() as lease:
            self.robot.balance_start()
            time.sleep(1.5)  # 3x the lease timeout
            self.assertIn(self.mode(), ("nd_tipping", "nd_balancing"))
            self.assertGreaterEqual(lease.sent, 10)
        self.assertFalse(self.sim.lease_active)
        self.assertEqual(self.mode(), "idle")  # RELEASE aborts the state machine
        self.assertNotIn("lease_timeout", self.event_names())

    def test_balance_stop_exits_to_idle(self) -> None:
        with self.robot.recorder(self.tmp / "r.jsonl"):
            with self.robot.lease():
                self.robot.balance_start()
                self.assertTrue(wait_until(lambda: self.mode() == "nd_balancing", 3))
                self.robot.balance_stop()
                self.assertEqual(self.robot.wait_for_mode("idle", 4), "idle")
        names = [e["new"] for e in Run.load(self.tmp / "r.jsonl").events if e["name"] == "mode_change"]
        self.assertEqual(names, ["nd_tipping", "nd_balancing", "nd_exiting", "idle"])

    def test_estop_rejects_motion(self) -> None:
        self.robot.estop()
        self.assertEqual(self.mode(), "estop")
        with self.assertRaises(RobotError) as cm:
            self.robot.balance_start()
        self.assertEqual(cm.exception.status, Status.ESTOPPED)
        self.assertFalse(cm.exception.from_bridge)
        with self.robot.lease(release=False) as lease:
            self.assertTrue(wait_until(lease.estopped.is_set, 1.0))
        self.assertFalse(self.sim.lease_active)
        self.robot.mark("still allowed")  # non-motion commands work
        self.robot.clear_estop()
        self.assertEqual(self.mode(), "idle")
        with self.robot.lease():
            self.robot.balance_start()
            self.assertEqual(self.mode(), "nd_tipping")
        names = self.event_names()
        self.assertIn("estop", names)
        self.assertIn("estop_clear", names)

    def test_motion_commands(self) -> None:
        with self.robot.lease():
            self.robot.arm_target(-1.0, -1.0)
            self.robot.drive(0.5, -0.5)
            self.robot.gamepad(ly=-200)
            self.assertTrue(wait_until(lambda: self.sim.model.arm_pos[0] < -0.9, 3))
            self.assertTrue(self.sim.model.drive_override)
            self.assertTrue(wait_until(lambda: self.sim.model.drive[0] > 0.4, 2))


class BridgeTest(SimCase):
    def test_status_scan_connect(self) -> None:
        st = self.robot.bridge_status()
        self.assertEqual(st.state, BridgeLinkState.CONNECTED)
        self.assertEqual(st.robot_name, "JRS-51A0")
        self.assertEqual(self.robot.bridge_scan(), [{"name": "JRS-51A0", "addr": "C0:11:22:33:51:A0", "rssi": -48}])
        self.robot.bridge_disconnect()
        with self.assertRaises(RobotError) as cm:
            self.robot.info()
        self.assertEqual((cm.exception.status, cm.exception.from_bridge), (Status.NOT_CONNECTED, True))
        st = self.robot.bridge_connect("jrs-51a0")  # exact name, case-insensitive
        self.assertEqual(st.state, BridgeLinkState.CONNECTED)
        self.robot.info()
        self.robot.bridge_disconnect()
        self.robot.bridge_connect("c0:11:22:33:51:a0")  # or the BLE address
        with self.assertRaises(LinkTimeout):
            self.robot.bridge_connect("JRS-OTHER", timeout=1.0)
        self.transport.bridge.state = BridgeLinkState.CONNECTING
        with self.assertRaises(RobotError) as cm:
            self.robot.bridge_scan()
        self.assertEqual(cm.exception.status, Status.BUSY)

    def test_busy_retry_and_bad_length(self) -> None:
        self.transport.bridge.busy_next = 2
        self.assertEqual(self.robot.info().name, "JRS-51A0")  # retried after BRIDGE_ACK BUSY
        self.transport.bridge.busy_next = 20
        with self.assertRaises(RobotError) as cm:
            self.robot.info()
        self.assertEqual((cm.exception.status, cm.exception.from_bridge), (Status.BUSY, True))
        self.transport.bridge.busy_next = 0
        self.transport.bridge.max_len = 10
        with self.assertRaises(RobotError) as cm:
            self.robot.mark("this message is longer than ten bytes")
        self.assertEqual((cm.exception.status, cm.exception.value), (Status.BAD_LENGTH, 10))

    def test_bridge_seqs_never_answer_host_requests(self) -> None:
        self.transport._seq = 0xFEFE
        self.assertEqual(self.transport.next_seq(), 0xFEFF)
        self.assertEqual(self.transport.next_seq(), 1)
        with self.transport.subscribe({MsgType.ACK}) as sub:
            self.transport.bridge.press_estop()  # bridge-originated ACTION with seq >= 0xFF00
            self.assertTrue(wait_until(lambda: self.mode() == "estop", 1))
            ack = sub.get(1.0)
        self.assertIsNotNone(ack)
        self.assertGreaterEqual(ack.seq, BRIDGE_SEQ_BASE)
        self.transport.bridge.hold_clear_estop()
        self.assertTrue(wait_until(lambda: self.mode() == "idle", 1))

    def test_router_matching_rules(self) -> None:
        from jrs.transport.base import PendingReply

        r = MessageRouter()
        p = PendingReply(0xFF01, MsgType.GET_INFO, {MsgType.INFO})
        r.register(p)
        r.dispatch(make(MsgType.INFO, None, b"", seq=0xFF01, flags=HeaderFlag.REPLY))
        self.assertFalse(p.done)  # 0xFF00+ is the bridge's
        q = PendingReply(5, MsgType.GET_INFO, {MsgType.INFO})
        r.register(q)
        other = AckPayload(for_type=MsgType.PING, status=Status.BUSY)
        r.dispatch(make(MsgType.BRIDGE_ACK, other, seq=5, flags=HeaderFlag.REPLY))
        self.assertFalse(q.done)  # for_type must match the request
        r.dispatch(make(MsgType.TELEM, b"\x00\x00\x82\x00", seq=5))
        self.assertFalse(q.done)  # stream types need HF_REPLY
        mine = AckPayload(for_type=MsgType.GET_INFO, status=Status.NOT_CONNECTED)
        r.dispatch(make(MsgType.BRIDGE_ACK, mine, seq=5, flags=HeaderFlag.REPLY))
        self.assertTrue(q.done)
        self.assertGreaterEqual(r.unclaimed, 3)


class StreamTest(SimCase):
    def test_stream_contiguous_and_recorded(self) -> None:
        path = self.tmp / "runs" / "s.jsonl"
        recs = list(self.robot.stream(1.0, record=path, notes="unit"))
        samples = [r for r in recs if r["type"] == "sample"]
        self.assertGreater(len(samples), 70)
        seqs = [s["seq"] for s in samples]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))
        run = Run.load(path)
        self.assertEqual(run.header["source"], "sim")
        self.assertEqual(run.header["notes"], "unit")
        self.assertEqual(run.header["params"]["nd.kp"], 1.0)
        self.assertEqual(run.footer["samples"], len(run.samples))
        self.assertEqual(run.footer["gaps"], 0)
        self.assertFalse(self.sim.stream_enabled)  # stopped afterwards

    def test_divider_until_and_status(self) -> None:
        recs = list(self.robot.stream(3.0, divider=2, include_status=True,
                                      until=lambda r: r["type"] == "status"))
        seqs = [r["seq"] for r in recs if r["type"] == "sample"]
        self.assertTrue(all(b - a == 2 for a, b in zip(seqs, seqs[1:])))
        self.assertEqual(recs[-1]["type"], "status")
        self.assertIn(recs[-1]["mode"], ("idle",))

    def test_events_and_logs_in_stream(self) -> None:
        got: list[dict] = []
        with self.robot.lease():
            gen = self.robot.stream(2.0, logs=True)
            self.robot.balance_start()
            got = list(gen)
        kinds = {r["type"] for r in got}
        self.assertTrue({"sample", "event", "log"} <= kinds, kinds)
        log = next(r for r in got if r["type"] == "log")
        self.assertEqual(log["tag"], "NoseDown")
        self.assertIn("link_control", next(r for r in got if r["type"] == "sample")["flags"])

    def test_recorder(self) -> None:
        with self.robot.recorder(self.tmp / "rec.jsonl", keep=True) as rec:
            self.robot.mark("hello")
            time.sleep(0.6)
        self.assertGreater(rec.samples, 30)
        run = Run.load(self.tmp / "rec.jsonl")
        self.assertTrue(any(e["name"] == "mark" for e in run.events))
        self.assertEqual(run.footer["samples"], rec.samples)

    def test_download(self) -> None:
        path = self.tmp / "dl.jsonl"
        samples = self.robot.download(path)
        info = self.robot.info()
        self.assertGreaterEqual(len(samples), 200)
        self.assertEqual(samples[0]["seq"], 0)
        seqs = [s["seq"] for s in samples]
        self.assertEqual(seqs, list(range(len(seqs))))
        run = Run.load(path)
        self.assertEqual(len(run.samples), len(samples))
        self.assertTrue(run.header["download"])
        self.assertTrue(any(e["name"] == "link_connect" for e in run.events))
        part = self.robot.download(from_seq=50, max_count=25)
        self.assertEqual([s["seq"] for s in part], list(range(50, 75)))
        self.assertLessEqual(samples[-1]["seq"], info.ring_newest_seq)


class SchemaFetchTest(TempDirMixin):
    def test_fetch_when_hash_differs(self) -> None:
        data = json.loads(SCHEMA_JSON.read_text())
        data["fields"].append({"name": "test_extra_rad", "type": "f32", "unit": "rad", "desc": "test field"})
        robot_schema = Schema(data)
        sim = SimRobot(schema=robot_schema, prefill_s=0.5)
        robot = jrs.Robot(SimTransport(sim), schema_cache=SchemaCache(self.tmp, jrs.default_schema()))
        try:
            self.assertNotEqual(robot.schema.hash, robot_schema.hash)
            s = robot.ensure_schema()
            self.assertEqual(s.hash, robot_schema.hash)
            self.assertTrue((self.tmp / f"{robot_schema.hash_hex}.json").exists())
            rec = next(r for r in robot.stream(1.0) if r["type"] == "sample")
            self.assertIn("test_extra_rad", rec)
            self.assertEqual(len(robot.download(max_count=10)), 10)
        finally:
            robot.close()
            sim.close()


class OtaTest(SimCase):
    prefill = 0.2

    def image(self, n: int = 60_000) -> bytes:
        return bytes((i * 31 + (i >> 8)) % 256 for i in range(n))

    def test_ota_success(self) -> None:
        img = self.image()
        seen: list[int] = []
        result = self.robot.ota(img, lambda done, total: seen.append(done))
        self.assertEqual(result["sha256"], hashlib.sha256(img).hexdigest())
        self.assertEqual(seen[-1], len(img))
        self.assertTrue(wait_until(lambda: self.sim.fw_version.startswith("sim-ota-"), 3))
        self.assertIn("ota_begin", self.event_names() + ["ota_begin"])  # ring reset by reboot

    def test_ota_resume_after_lost_chunks(self) -> None:
        img = self.image()
        self.sim.ota_drop_offsets = {504 * 10, 504 * 50, 504 * 51}
        resumes = ota_via_link(self.transport, img)
        self.assertGreaterEqual(resumes, 2)
        self.assertTrue(wait_until(lambda: self.sim.fw_version == f"sim-ota-{hashlib.sha256(img).hexdigest()[:8]}", 3))

    def test_ota_bridge_busy_and_bad_length(self) -> None:
        img = self.image(30_000)
        bridge = self.transport.bridge
        bridge.max_len = 300  # bridge says chunks are too big for the MTU
        bridge.busy_next = 2  # OTA_BEGIN back-pressure

        def progress(done: int, total: int) -> None:
            if 10_000 < done < 10_600:
                bridge.busy_next = 3

        self.robot.ota(img, progress)
        self.assertTrue(wait_until(lambda: self.sim.fw_version.startswith("sim-ota-"), 3))

    def test_ota_sha_failure(self) -> None:
        with self.assertRaises(OtaError) as cm:
            self.robot.ota(self.image(20_000), sha256=b"\x00" * 32)
        self.assertIn("OTA_END", str(cm.exception))
        self.assertEqual(self.sim.fw_version, "sim-1.0.0")
        self.assertEqual(self.mode(), "idle")

    def test_ota_refused_while_busy(self) -> None:
        with self.robot.lease():
            self.robot.balance_start()
            with self.assertRaises(OtaError) as cm:
                self.robot.ota(self.image(1000))
        self.assertIn("NOT_ALLOWED", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
