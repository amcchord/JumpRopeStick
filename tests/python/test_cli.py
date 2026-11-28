"""CLI smoke tests: ``python -m jrs ... --via sim`` and the offline telemetry commands."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import unittest

from helpers import LEGACY_JSONL, REPO, TOOLS, TempDirMixin, legacy_raw_path, run_cli, threads_settle

from jrs.sim import SimHttpServer, SimRobot
from jrs.telemetry.jsonl import Run


class CliSimTest(TempDirMixin):
    def ok(self, *args: str) -> subprocess.CompletedProcess[str]:
        r = run_cli(*args)
        self.assertEqual(r.returncode, 0, f"{args}: {r.stderr}")
        return r

    def test_help_and_version(self) -> None:
        r = self.ok("--help")
        for cmd in ("ports", "bridge", "info", "ping", "param", "action", "estop", "clear-estop", "mark",
                    "stream", "download", "ota", "telemetry", "sim"):
            self.assertIn(cmd, r.stdout)
        self.assertIn("jrs", self.ok("--version").stdout)

    def test_info_ping_params(self) -> None:
        info = json.loads(self.ok("info", "--via", "sim", "--json").stdout)
        self.assertEqual(info["schema_hash"], info["host_schema_hash"])
        self.assertIn("min_ms", json.loads(self.ok("ping", "--via", "sim", "-n", "2", "--json").stdout))
        params = json.loads(self.ok("param", "list", "nd.", "--via", "sim", "--json").stdout)
        self.assertTrue(all(p["name"].startswith("nd.") for p in params))
        p = json.loads(self.ok("param", "set", "nd.kp", "2.5", "--via", "sim", "--json").stdout)
        self.assertEqual(p["value"], 2.5)
        self.assertIn("nd.ki", self.ok("param", "get", "nd.ki", "--via", "sim").stdout)
        self.ok("param", "save", "--via", "sim")

    def test_actions(self) -> None:
        r = json.loads(self.ok("action", "balance_start", "--hold", "0.8", "--via", "sim", "--json").stdout)
        self.assertEqual(r["action"], "balance_start")
        self.ok("estop", "--via", "sim")
        self.ok("clear-estop", "--via", "sim")
        self.ok("release", "--via", "sim")
        self.ok("mark", "hello", "--via", "sim")
        evs = json.loads(self.ok("events", "--via", "sim", "--json").stdout)
        self.assertEqual(evs[0]["name"], "boot")
        bad = run_cli("action", "moonwalk", "--via", "sim")
        self.assertEqual(bad.returncode, 1)
        self.assertIn("unknown action", bad.stderr)

    def test_bridge_and_ports(self) -> None:
        st = json.loads(self.ok("bridge", "status", "--via", "sim", "--json").stdout)
        self.assertEqual(st["state"], "connected")
        self.assertIn("JRS-51A0", self.ok("bridge", "scan", "--via", "sim").stdout)
        self.assertIn("connected to JRS-51A0", self.ok("bridge", "connect", "JRS-51A0", "--via", "sim").stdout)
        self.assertIsInstance(json.loads(self.ok("ports", "--json").stdout), list)
        r = run_cli("bridge", "status", "--via", "wifi", "--host", "127.0.0.1:9")
        self.assertEqual(r.returncode, 1)

    def test_stream_and_download(self) -> None:
        out = self.tmp / "runs" / "s.jsonl"
        r = self.ok("stream", "--via", "sim", "--seconds", "1", "-o", str(out), "--summary", "--notes", "cli test")
        self.assertIn("# Run summary: s.jsonl", r.stdout)
        run = Run.load(out)
        self.assertEqual(run.header["notes"], "cli test")
        self.assertGreater(len(run.samples), 60)
        r = self.ok("stream", "--via", "sim", "--seconds", "0.5", "--logs", "--status")
        recs = [json.loads(line) for line in r.stdout.splitlines()]
        self.assertTrue(all(x["type"] in ("sample", "event", "log", "status") for x in recs))
        d = json.loads(self.ok("download", "--via", "sim", "-o", str(self.tmp / "d.jsonl"), "--json").stdout)
        self.assertGreaterEqual(d["samples"], 200)
        r = self.ok("download", "--via", "sim", "--max", "10")
        self.assertEqual(len(r.stdout.splitlines()), 10)

    def test_ota_sim(self) -> None:
        fw = self.tmp / "firmware.bin"
        fw.write_bytes(os.urandom(40_000))
        r = self.ok("ota", "--via", "sim", str(fw))
        self.assertIn("OTA 100%", r.stderr)
        self.assertIn("OTA complete", r.stdout)
        missing = run_cli("ota", "--via", "sim", str(self.tmp / "nope.bin"))
        self.assertNotEqual(missing.returncode, 0)

    def test_errors(self) -> None:
        r = run_cli("info", "--via", "wifi")
        self.assertEqual(r.returncode, 1)
        self.assertIn("--host", r.stderr)


class CliWifiOtaTest(TempDirMixin):
    """The exact invocation PlatformIO's OTA upload env uses: python -m jrs ota --via wifi --host $UPLOAD_PORT fw.bin"""

    def setUp(self) -> None:
        super().setUp()
        self.sim = SimRobot(prefill_s=0.2)
        self.server = SimHttpServer(self.sim).start()
        self.addCleanup(self._close)
        self.fw = self.tmp / "firmware.bin"
        self.fw.write_bytes(os.urandom(70_000))

    def _close(self) -> None:
        self.server.close()
        self.sim.close()
        threads_settle()

    def test_url_and_bare_host(self) -> None:
        for host in (self.server.url, f"127.0.0.1:{self.server.port}"):
            r = run_cli("ota", "--via", "wifi", "--host", host, str(self.fw))
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("OTA 100%", r.stderr)

    def test_failure_exit_code(self) -> None:
        r = run_cli("ota", "--via", "wifi", "--host", "127.0.0.1:9", str(self.fw))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("error:", r.stderr)


class CliTelemetryTest(TempDirMixin):
    def test_convert_legacy_reproduces_committed_dataset(self) -> None:
        out = self.tmp / "legacy.jsonl"
        r = run_cli("telemetry", "convert-legacy", str(legacy_raw_path()), "-o", str(out), "--summary",
                    "--created-utc", "2026-11-28T00:00:00Z", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        stats = json.loads(r.stdout)
        self.assertEqual((stats["lines_in"], stats["duplicates_removed"]), (3036, 2691))
        self.assertTrue((self.tmp / "legacy.summary.md").exists())
        if LEGACY_JSONL.exists():
            self.assertEqual(out.read_text(), LEGACY_JSONL.read_text())

    def test_summarize_and_csv(self) -> None:
        if not LEGACY_JSONL.exists():
            self.skipTest("dataset missing")
        r = run_cli("telemetry", "summarize", str(LEGACY_JSONL))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("## Mode timeline", r.stdout)
        csv_path = self.tmp / "x.csv"
        r = run_cli("telemetry", "to-csv", str(LEGACY_JSONL), "-o", str(csv_path))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(len(csv_path.read_text().splitlines()), 212)
        r = run_cli("telemetry", "to-csv", str(LEGACY_JSONL), "-o", "-")
        self.assertTrue(r.stdout.startswith("t_ms,"))

    @unittest.skipUnless(os.name == "posix", "pty needs POSIX")
    def test_sim_pty_prints_path(self) -> None:
        r = run_cli("sim", "--pty", "--seconds", "0.5", "--prefill", "0")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertRegex(r.stdout, r"pty: /dev/\S+")


class ExamplesTest(TempDirMixin):
    def run_example(self, name: str, *args: str) -> subprocess.CompletedProcess[str]:
        env = dict(os.environ, PYTHONPATH=str(TOOLS), JRS_CACHE=str(self.tmp / "cache"))
        return subprocess.run([sys.executable, str(TOOLS / "examples" / name), *args], capture_output=True,
                              text=True, timeout=120, env=env, cwd=str(REPO))

    def test_balance_trial_sim(self) -> None:
        out = self.tmp / "trial.jsonl"
        r = self.run_example("balance_trial.py", "--sim", "--seconds", "2.5", "--set", "nd.kp=2", "-o", str(out))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("# Run summary", r.stdout)
        result = json.loads(r.stdout.strip().splitlines()[-1])
        self.assertEqual(result["params"], {"nd.kp": 2.0})
        self.assertGreater(result["balanced_s"], 0.5)
        run = Run.load(out)
        self.assertEqual(run.header["params_changed"], {"nd.kp": 2.0})
        marks = [e["text"] for e in run.events if e["name"] == "mark"]
        self.assertEqual(marks, ["sim_balance_kp2 start", "sim_balance_kp2 end"])
        self.assertEqual(run.samples[-1]["mode"], "idle")

    def test_param_sweep_sim(self) -> None:
        r = self.run_example("param_sweep.py", "nd.kp", "1", "3", "--sim", "--seconds", "1.5", "--pause", "0",
                             "--out-dir", str(self.tmp))
        self.assertEqual(r.returncode, 0, r.stderr)
        table = [line for line in r.stdout.splitlines() if line.startswith("|")]
        self.assertEqual(len(table), 4)
        self.assertIn("| nd.kp | balanced_s", table[0])
        self.assertEqual(len(list(self.tmp.glob("*_sim_sweep_kp*.jsonl"))), 2)


if __name__ == "__main__":
    unittest.main()
