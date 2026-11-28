"""WifiTransport against the HTTP stub of the robot's /api endpoints (backed by the simulator)."""

from __future__ import annotations

import hashlib
import json
import time
import unittest

from helpers import SCHEMA_JSON, TempDirMixin, threads_settle, wait_until

import jrs
from jrs.errors import LinkError, OtaError
from jrs.protocol import MsgType, PingPayload, make
from jrs.schema import Schema, SchemaCache
from jrs.sim import SimHttpServer, SimRobot
from jrs.telemetry.jsonl import Run
from jrs.transport.wifi import WifiTransport, pack_link, parse_blob, parse_host, unpack_link


class HelpersTest(unittest.TestCase):
    def test_parse_host(self) -> None:
        self.assertEqual(parse_host("192.168.1.42"), ("192.168.1.42", 80))
        self.assertEqual(parse_host("http://192.168.1.42"), ("192.168.1.42", 80))
        self.assertEqual(parse_host("http://192.168.1.42:8080/"), ("192.168.1.42", 8080))
        self.assertEqual(parse_host("robot.local:81"), ("robot.local", 81))
        self.assertEqual(parse_host(" jrs-1a2b.local "), ("jrs-1a2b.local", 80))
        for bad in ("", "https://x"):
            with self.assertRaises(LinkError):
                parse_host(bad)

    def test_link_framing(self) -> None:
        msgs = [make(MsgType.PING, PingPayload(i), seq=i).encode() for i in range(3)]
        body = pack_link(msgs)
        self.assertEqual(body[:2], b"\x08\x00")  # u16 little-endian length
        self.assertEqual(unpack_link(body), msgs)
        with self.assertRaises(Exception):
            unpack_link(body[:-1])


class WifiCase(TempDirMixin):
    def setUp(self) -> None:
        super().setUp()
        self.sim = SimRobot(prefill_s=2.0, seed=9)
        self.server = SimHttpServer(self.sim).start()
        self.robot = jrs.Robot(WifiTransport(self.server.url), schema_cache=SchemaCache(None))
        self.addCleanup(self._close)

    def _close(self) -> None:
        self.robot.close()
        self.server.close()
        self.sim.close()
        threads_settle()


class WifiTest(WifiCase):
    def test_info_ping_params(self) -> None:
        info = self.robot.info()
        self.assertEqual(info.schema_hash, jrs.default_schema().hash)
        self.assertEqual(info.link_mtu, 0)  # no BLE client
        self.assertLess(self.robot.ping(), 1.0)
        self.assertEqual(len(self.robot.params()), 19)
        self.assertEqual(self.robot.set_param("nd.kp", 1.7).value, 1.7)
        api = self.robot.transport.http_json("GET", "/api/params")
        self.assertAlmostEqual(next(p for p in api if p["name"] == "nd.kp")["value"], 1.7, places=5)
        api_info = self.robot.transport.http_json("GET", "/api/info")
        self.assertEqual(api_info["schema_hash"], info.schema_hash_hex)
        updated = self.robot.transport.http_json("POST", "/api/params", {"nd.kd": 2.5})
        self.assertEqual(updated[0]["value"], 2.5)

    def test_lease_over_http(self) -> None:
        with self.robot.lease():
            self.robot.balance_start()
            time.sleep(1.0)
            self.assertTrue(self.sim.lease_active)
            self.assertIn(self.sim.model.mode_name(), ("nd_tipping", "nd_balancing"))
        self.assertFalse(self.sim.lease_active)

    def test_stream_by_polling(self) -> None:
        path = self.tmp / "w.jsonl"
        recs = []
        gen = self.robot.stream(1.5, record=path)
        for rec in gen:
            recs.append(rec)
            if len(recs) == 20:
                self.robot.mark("during stream")
        samples = [r for r in recs if r["type"] == "sample"]
        self.assertGreater(len(samples), 100)
        seqs = [s["seq"] for s in samples]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))
        self.assertTrue(any(r["type"] == "event" and r["name"] == "mark" for r in recs))
        self.assertEqual(Run.load(path).footer["gaps"], 0)
        self.assertEqual(Run.load(path).header["source"], "wifi")

    def test_stream_divider(self) -> None:
        seqs = [r["seq"] for r in self.robot.stream(0.8, divider=4) if r["type"] == "sample"]
        self.assertGreater(len(seqs), 5)
        self.assertTrue(all(s % 4 == 0 for s in seqs))

    def test_download_blob(self) -> None:
        samples = self.robot.download(self.tmp / "d.jsonl")
        self.assertGreaterEqual(len(samples), 200)
        self.assertEqual(samples[0]["seq"], 1)  # "seq > since" with since=0 cannot return seq 0
        hdr, raw = parse_blob(self.sim.telemetry_blob(10, 5))
        self.assertEqual((hdr.count, len(raw), hdr.sample_size), (5, 5, 130))
        part = self.robot.download(from_seq=100, max_count=600)
        self.assertEqual(part[0]["seq"], 100)

    def test_events_and_wait_for_mode(self) -> None:
        with self.robot.lease():
            self.robot.balance_start()
            self.assertEqual(self.robot.wait_for_mode("nd_balancing", 4), "nd_balancing")
        names = [e["name"] for e in self.robot.events()]
        self.assertIn("balance_engaged", names)
        api = self.robot.transport.http_json("GET", "/api/events?since=0")
        self.assertEqual(len(api), len(names))

    def test_ota_http(self) -> None:
        img = bytes(range(256)) * 300
        sent: list[int] = []
        result = self.robot.ota(img, lambda d, t: sent.append(d), wait=5)
        self.assertEqual(sent[-1], len(img))
        self.assertEqual(result["fw_version"], f"sim-ota-{hashlib.sha256(img).hexdigest()[:8]}")

    def test_ota_http_sha_mismatch(self) -> None:
        with self.assertRaises(OtaError) as cm:
            self.robot.ota(b"\x01" * 5000, sha256=b"\x02" * 32)
        self.assertIn("sha256 mismatch", str(cm.exception))
        self.assertEqual(self.sim.fw_version, "sim-1.0.0")


class WifiSchemaFetchTest(TempDirMixin):
    def test_schema_endpoint(self) -> None:
        data = json.loads(SCHEMA_JSON.read_text())
        data["fields"].append({"name": "wifi_extra", "type": "u16", "unit": "", "desc": "test"})
        sim = SimRobot(schema=Schema(data), prefill_s=0.5)
        with SimHttpServer(sim) as srv:
            robot = jrs.Robot(WifiTransport(srv.url), schema_cache=SchemaCache(self.tmp))
            try:
                self.assertEqual(robot.ensure_schema().sample_size, 132)
                self.assertIn("wifi_extra", robot.download(max_count=3)[0])
            finally:
                robot.close()
        sim.close()


class WifiErrorsTest(unittest.TestCase):
    def test_unreachable(self) -> None:
        t = WifiTransport("127.0.0.1:9", timeout=1.0)
        with self.assertRaises(LinkError):
            jrs.Robot(t).info()
        t.close()

    def test_no_reply_in_response(self) -> None:
        sim = SimRobot(prefill_s=0)
        with SimHttpServer(sim) as srv:
            t = WifiTransport(srv.url)
            t.send(make(MsgType.HEARTBEAT))  # fire-and-forget: empty response is fine
            self.assertTrue(wait_until(lambda: sim.lease_active, 1))
            with self.assertRaises(LinkError):
                t.request(make(MsgType.HEARTBEAT), {MsgType.ACK})
            t.close()
        sim.close()


if __name__ == "__main__":
    unittest.main()
