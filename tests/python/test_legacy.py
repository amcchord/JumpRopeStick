"""Legacy log conversion (docs/telemetry.md section "Legacy logs")."""

from __future__ import annotations

import io
import json
import math
import unittest

from helpers import LEGACY_JSONL, LEGACY_SUMMARY, legacy_raw_path

from jrs.telemetry.jsonl import Run, RunWriter
from jrs.telemetry.legacy import convert_legacy
from jrs.telemetry.summarize import summarize

SYNTHETIC = """\
[  130498] INFO  [IMU       ] pitch=3.7 deg  accel=(0.96,-0.06,-0.05)  gyro=(-5.1,41.3,39.0)  flip=no
[  130208] INFO  [Drive     ] PPM L=1500us R=1600us  drive L=0.00 R=0.25
[  130498] INFO  [IMU       ] pitch=3.7 deg  accel=(0.96,-0.06,-0.05)  gyro=(-5.1,41.3,39.0)  flip=no
[  141583] INFO  [NoseDown  ] Starting -- tipping forward (arms only)
[  141585] INFO  [NoseDown  ] Tipping: pitch=0.1 deg, confirm=0/10, elapsed=1 ms
[  142786] INFO  [NoseDown  ] Pitch 75.3 deg confirmed -- PID engaged, ramping arms slowly
[  142788] INFO  [NoseDown  ] BAL: pitch=-75.3 err=-0.26 pid=0.21 t=0% nomL=-5.45 nomR=-1.05 armL=-5.27 armR=-0.87 sens=1.17
[  143039] INFO  [NoseDown  ] BAL: pitch=-108.1 err=0.32 pid=0.71 ramp=3% nomL=-5.39 nomR=-1.13 armL=-4.71 armR=-0.45 sens=1.06
[  144205] INFO  [IMU       ] pitch=-99.9 deg  accel=(-0.16,0.91,-0.06)  gyro=(-3.6,36.9,51.0)  flip=YES
[  145249] INFO  [NoseDown  ] Lost balance (noseDown=17.2 deg) -- re-entering tipping
[  146000] WARN  [Motor     ] Stopped motor 127 (clearFaults=1)
[  147000] INFO  [NoseDown  ] Timeout -- aborting, pitch was 12.0 deg
[  148000] INFO  [SelfRight ] Starting -- arms to prep (-1.79)
[  148500] INFO  [SelfRight ] Pushing -- arms to 0.50 (arms only)
[  149300] INFO  [SelfRight ] Done -- arms to Front, back to idle
garbage line without timestamp
"""


class SyntheticTest(unittest.TestCase):
    def setUp(self) -> None:
        self.res = convert_legacy(io.StringIO(SYNTHETIC), source_file="t.raw.log", created_utc="2026-01-01T00:00:00Z")

    def test_stats(self) -> None:
        st = self.res.stats
        self.assertEqual(st["lines_in"], 16)
        self.assertEqual(st["duplicates_removed"], 1)
        self.assertEqual(st["unparsed"], 1)
        self.assertEqual((st["imu"], st["bal"], st["drive"]), (2, 2, 1))

    def test_sorted_and_typed(self) -> None:
        ts = [r["t_ms"] for r in self.res.records]
        self.assertEqual(ts, sorted(ts))
        self.assertEqual(self.res.records[0]["t_ms"], 130208)  # Drive line sorted before the IMU line

    def test_imu_sample(self) -> None:
        imu = [s for s in self.res.samples if "accel_x_g" in s]
        self.assertEqual(imu[0]["pitch_rad"], round(math.radians(3.7), 4))
        self.assertEqual(imu[0]["gyro_z_dps"], 39.0)
        self.assertEqual(imu[0]["pitch_rate_rad_s"], round(math.radians(39.0), 4))
        self.assertEqual(imu[0]["flags"], [])
        self.assertEqual(imu[1]["flags"], ["upside_down"])
        self.assertTrue(all(s["partial"] for s in self.res.samples))
        self.assertEqual(imu[0]["mode"], "idle")

    def test_bal_and_drive(self) -> None:
        bal = [s for s in self.res.samples if "bal_err_rad" in s]
        b0 = bal[0]
        self.assertEqual(b0["mode"], "nd_balancing")
        self.assertEqual(b0["pitch_rad"], round(math.radians(-75.3), 4))
        self.assertEqual((b0["bal_err_rad"], b0["bal_out_rad"], b0["bal_ramp"]), (-0.26, 0.21, 0.0))
        self.assertEqual((b0["arm_l_tgt_rad"], b0["arm_r_tgt_rad"]), (-5.27, -0.87))
        self.assertEqual((b0["bal_nom_l_rad"], b0["bal_nom_r_rad"], b0["bal_sens"]), (-5.45, -1.05, 1.17))
        self.assertEqual(bal[1]["bal_ramp"], 0.03)  # newer "ramp=" spelling also parsed
        drv = [s for s in self.res.samples if "ppm_l_us" in s][0]
        self.assertEqual((drv["ppm_l_us"], drv["ppm_r_us"], drv["drive_l"], drv["drive_r"]), (1500, 1600, 0.0, 0.25))

    def test_events(self) -> None:
        evs = self.res.events
        changes = [(e["old"], e["new"]) for e in evs if e["name"] == "mode_change"]
        self.assertEqual(changes, [("idle", "nd_tipping"), ("nd_tipping", "nd_balancing"), ("nd_balancing", "nd_tipping"),
                                   ("nd_tipping", "idle"), ("idle", "self_right_prep"),
                                   ("self_right_prep", "self_right_push"), ("self_right_push", "idle")])
        mc = next(e for e in evs if e["name"] == "mode_change" and e["new"] == "nd_balancing")
        self.assertEqual((mc["a"], mc["b"]), (21.0, 22.0))
        named = {e["name"]: e for e in evs if e["name"] != "mode_change"}
        self.assertEqual(named["balance_engaged"]["a"], round(math.radians(-75.3), 4))
        self.assertEqual(named["balance_lost"]["a"], round(math.radians(-17.2), 4))
        self.assertEqual(named["tip_timeout"]["a"], round(math.radians(-12.0), 4))
        self.assertEqual([e["index"] for e in evs], list(range(1, len(evs) + 1)))

    def test_logs(self) -> None:
        logs = self.res.logs
        texts = [lg["text"] for lg in logs]
        self.assertIn("Tipping: pitch=0.1 deg, confirm=0/10, elapsed=1 ms", texts)
        warn = next(lg for lg in logs if lg["tag"] == "Motor")
        self.assertEqual(warn["level"], "WARN")
        self.assertEqual(logs[-1]["text"], "garbage line without timestamp")

    def test_header(self) -> None:
        h = self.res.header
        self.assertEqual(h["source"], "legacy-log")
        self.assertIsNone(h["sample_rate_hz"])
        self.assertIn("bal_sens", h["fields"])
        self.assertEqual(h["legacy"]["duplicates_removed"], 1)


class BalanceLogTest(unittest.TestCase):
    def convert(self) -> tuple[dict, list[dict], str]:
        with open(legacy_raw_path(), encoding="utf-8") as fh:
            res = convert_legacy(fh, source_file="2026-02-07_nose_down_balance.raw.log",
                                 created_utc="2026-11-28T00:00:00Z")
        buf = io.StringIO()
        with RunWriter(buf, res.header) as w:
            w.write_many(res.records)
            text = buf.getvalue()
        text = buf.getvalue()
        return res.stats, res.records, text

    def test_counts(self) -> None:
        stats, records, _ = self.convert()
        self.assertEqual(stats["lines_in"], 3036)
        self.assertEqual(stats["duplicates_removed"], 2691)
        self.assertEqual(stats["unparsed"], 0)
        self.assertEqual((stats["samples"], stats["events"], stats["logs"]), (211, 21, 123))
        engaged = [r for r in records if r.get("name") == "balance_engaged"]
        self.assertEqual(len(engaged), 5)

    def test_committed_dataset_is_current(self) -> None:
        if not LEGACY_JSONL.exists():
            self.skipTest("standardized dataset not generated yet")
        _, _, text = self.convert()
        self.assertEqual(LEGACY_JSONL.read_text(encoding="utf-8"), text,
                         "regenerate: python -m jrs telemetry convert-legacy <raw.log> --summary "
                         "--created-utc 2026-11-28T00:00:00Z")
        run = Run.load(LEGACY_JSONL)
        self.assertEqual(LEGACY_SUMMARY.read_text(encoding="utf-8"), summarize(run))
        first = json.loads(text.splitlines()[0])
        self.assertEqual(first["type"], "header")


if __name__ == "__main__":
    unittest.main()
