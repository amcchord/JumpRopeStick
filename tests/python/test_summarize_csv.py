"""Summaries (LLM first read), metrics, and CSV export."""

from __future__ import annotations

import csv
import io
import unittest

from helpers import LEGACY_JSONL

from jrs.schema import default_schema
from jrs.telemetry.csv_export import write_csv
from jrs.telemetry.jsonl import Run, RunWriter
from jrs.telemetry.metrics import run_metrics
from jrs.telemetry.records import make_header
from jrs.telemetry.summarize import summarize


def synthetic_run() -> Run:
    s = default_schema()
    buf = io.StringIO()
    hdr = make_header(s, "sim", robot={"name": "JRS-TEST", "fw_version": "v9"}, notes="unit test",
                      params={"nd.kp": 1.2, "nd.ki": 0.1, "nd.kd": 1.5, "drive.expo": 0.3},
                      extra={"divider": 1, "params_changed": {"nd.kp": 1.2}})
    w = RunWriter(buf, hdr)
    seq = 0
    for mode, n in (("idle", 100), ("nd_tipping", 80), ("nd_balancing", 300), ("nd_exiting", 120), ("idle", 50)):
        for i in range(n):
            if seq == 400:
                seq += 5  # a gap
            raw = {"seq": seq, "t_ms": 1000 + seq * 10, "mode": mode, "input": "link",
                   "flags": ["link_connected", "link_control", "can_ok"] + (["arm_l_enabled"] if mode != "idle" else []),
                   "pitch_rad": -1.5708 + 0.01 * ((i % 7) - 3) if mode == "nd_balancing" else 0.02,
                   "bal_err_rad": 0.01 * ((i % 7) - 3) if mode == "nd_balancing" else 0.0,
                   "arm_l_tgt_rad": -3.0, "arm_l_pos_rad": -3.02, "arm_r_tgt_rad": -3.0, "arm_r_pos_rad": -2.99,
                   "arm_l_tau_nm": 2.5 if mode == "nd_balancing" else 0.3, "arm_r_tau_nm": -1.5,
                   "arm_l_temp_c": 30 + seq // 200, "arm_r_temp_c": 29, "vbus_v": 24.0, "loop_max_us": 1000,
                   "arm_l_fault": 1 if seq == 450 else 0}
            w.write(s.decode(s.encode(raw)))
            seq += 1
    for idx, (t, name, a, b) in enumerate([(1990, "mode_change", 0, 21), (2790, "balance_engaged", -1.2, 0),
                                           (2790, "mode_change", 21, 22), (5800, "mode_change", 22, 23),
                                           (7000, "mode_change", 23, 0), (6000, "lease_timeout", 600, 0)], 1):
        rec = {"type": "event", "index": idx, "t_ms": t, "name": name, "a": a, "b": b}
        if name == "mode_change":
            rec.update(old=s.mode_name(a), new=s.mode_name(b))
        w.write(rec)
    w.write({"type": "log", "t_ms": 3000, "level": "WARN", "tag": "Motor", "text": "slow CAN"})
    w.close()
    return Run.from_text(buf.getvalue())


class SummarizeTest(unittest.TestCase):
    def test_synthetic(self) -> None:
        run = synthetic_run()
        md = summarize(run, title="unit")
        self.assertIn("# Run summary: unit", md)
        self.assertIn("robot=JRS-TEST fw=v9", md)
        self.assertIn("650 samples @ 100 Hz", md)
        self.assertIn("Gaps: 1 (5 samples missing)", md)
        self.assertIn("non-default: nd.kp", md)
        self.assertIn("nd_balancing", md)
        self.assertIn("| nd_balancing | 1 |", md)
        self.assertIn("lease_timeout x1", md)
        self.assertIn("arm_l_fault bits 0x01 in 1 samples", md)
        self.assertIn("WARN/ERROR", md)
        self.assertIn("balance_engaged pitch_rad=-1.200; mode nd_tipping->nd_balancing", md)
        self.assertLess(md.index("lease_timeout"), md.index("mode nd_exiting->idle"))  # events in time order
        self.assertNotIn("-0.000", md)
        self.assertLess(len(md), 2500)  # a few hundred tokens

    def test_metrics(self) -> None:
        m = run_metrics(synthetic_run())
        self.assertEqual(m["balanced_s"], 3.0)
        self.assertEqual(m["engaged"], 1)
        self.assertEqual(m["gaps"], 1)
        self.assertAlmostEqual(m["bal_err_rms_rad"], 0.02, places=3)
        self.assertEqual(m["peak_abs_tau_nm"], 2.5)

    def test_legacy_summary(self) -> None:
        if not LEGACY_JSONL.exists():
            self.skipTest("standardized dataset not generated yet")
        md = summarize(Run.load(LEGACY_JSONL))
        self.assertIn("211 samples (partial, legacy log lines)", md)
        self.assertIn("## Mode timeline (12 segments)", md)
        self.assertIn("balance_lost x5", md)
        self.assertIn("Gaps (>= 1 s without samples): 4", md)
        self.assertLess(len(md.split()), 450)

    def test_empty_run(self) -> None:
        md = summarize(Run.from_text('{"type":"header","source":"sim"}'))
        self.assertIn("0 samples", md)
        self.assertIn("none", md)


class CsvTest(unittest.TestCase):
    def test_columns_and_flags(self) -> None:
        buf = io.StringIO()
        n = write_csv(synthetic_run(), buf)
        self.assertEqual(n, 650)
        rows = list(csv.DictReader(io.StringIO(buf.getvalue())))
        self.assertEqual(len(rows), 650)
        cols = list(rows[0])
        self.assertEqual(cols[:3], ["seq", "t_ms", "loop_max_us"])
        self.assertNotIn("flags", cols)
        self.assertNotIn("type", cols)
        flag_cols = [c for c in cols if c.startswith("flag_")]
        self.assertEqual(len(flag_cols), len(default_schema().flags))
        self.assertEqual(rows[0]["mode"], "idle")
        self.assertEqual(rows[0]["flag_link_control"], "1")
        self.assertEqual(rows[0]["flag_estop"], "0")
        self.assertEqual(rows[150]["flag_arm_l_enabled"], "1")

    def test_partial_samples(self) -> None:
        if not LEGACY_JSONL.exists():
            self.skipTest("standardized dataset not generated yet")
        buf = io.StringIO()
        write_csv(Run.load(LEGACY_JSONL), buf)
        rows = list(csv.DictReader(io.StringIO(buf.getvalue())))
        self.assertEqual(len(rows), 211)
        self.assertIn("bal_sens", rows[0])
        self.assertIn("partial", rows[0])
        drive = next(r for r in rows if r["ppm_l_us"])
        self.assertEqual(drive["pitch_rad"], "")
        self.assertEqual(drive["flag_upside_down"], "")  # flags unknown on Drive lines


if __name__ == "__main__":
    unittest.main()
