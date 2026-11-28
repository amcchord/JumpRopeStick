"""JSONL writer/reader, footer and gap detection."""

from __future__ import annotations

import io
import json
import unittest

from helpers import TempDirMixin

from jrs.schema import default_schema
from jrs.telemetry.jsonl import GapTracker, Run, RunWriter, find_gaps, iter_records
from jrs.telemetry.records import make_header, split_log_text


def sample(seq: int | None, t: int, **kw: object) -> dict:
    rec: dict = {"type": "sample", "t_ms": t, "mode": "idle"}
    if seq is not None:
        rec["seq"] = seq
    rec.update(kw)
    return rec


class JsonlTest(TempDirMixin):
    def test_roundtrip_and_footer(self) -> None:
        hdr = make_header(default_schema(), "sim", notes="trial 7", params={"nd.kp": 1.2})
        path = self.tmp / "runs" / "x.jsonl"
        with RunWriter(path, hdr) as w:
            for i in range(100):
                w.write(sample(1000 + i, 10_000 + 10 * i, pitch_rad=-1.5))
            w.write({"type": "event", "index": 1, "t_ms": 10_500, "name": "mark", "a": 0.0, "b": 0.0, "text": "x"})
            w.write({"type": "log", "t_ms": 10_600, "level": "INFO", "tag": "NoseDown", "text": "hi"})
            w.write({"type": "header"})  # ignored
        lines = path.read_text().splitlines()
        self.assertEqual(json.loads(lines[0])["type"], "header")
        self.assertEqual(json.loads(lines[-1])["type"], "footer")
        run = Run.load(path)
        self.assertEqual(run.header["notes"], "trial 7")
        self.assertEqual(run.header["params"], {"nd.kp": 1.2})
        self.assertEqual(run.header["schema_hash"], default_schema().hash_hex)
        self.assertEqual(len(run.samples), 100)
        self.assertEqual(len(run.events), 1)
        self.assertEqual(len(run.logs), 1)
        self.assertEqual(run.footer, {"type": "footer", "samples": 100, "first_seq": 1000, "last_seq": 1099,
                                      "gaps": 0, "dropped": 0, "first_t_ms": 10_000, "last_t_ms": 10_990,
                                      "events": 1, "logs": 1})
        win = run.window(10_490, 10_510)
        self.assertEqual([r["type"] for r in win], ["sample", "sample", "event"])

    def test_reader_tolerates_unknown_and_junk(self) -> None:
        text = "\n".join([
            json.dumps({"type": "header", "format": "jrs-telemetry", "future_key": 1}),
            "not json",
            "",
            json.dumps({"type": "status", "t_ms": 5}),
            json.dumps(sample(1, 10, new_field=3)),
            json.dumps([1, 2]),
        ])
        run = Run.from_text(text)
        self.assertEqual(len(run.samples), 1)
        self.assertEqual(run.samples[0]["new_field"], 3)
        self.assertEqual(run.other[0]["type"], "status")
        self.assertIsNone(run.footer)
        self.assertEqual(len(list(iter_records(io.StringIO(text)))), 3)

    def test_seq_gap_detection(self) -> None:
        seqs = [1, 2, 3, 7, 8, 9, 20]
        gaps = find_gaps([sample(s, s * 10) for s in seqs])
        self.assertEqual([(g.after_seq, g.before_seq, g.missing) for g in gaps], [(3, 7, 3), (9, 20, 10)])
        g = GapTracker()
        for s in seqs:
            g.add(sample(s, s * 10))
        f = g.footer()
        self.assertEqual((f["gaps"], f["dropped"], f["first_seq"], f["last_seq"]), (2, 13, 1, 20))
        self.assertIn("3 missing", gaps[0].describe(0))

    def test_divider_and_reboot(self) -> None:
        self.assertEqual(find_gaps([sample(s, s * 10) for s in (0, 2, 4, 6, 10)], step=2)[0].missing, 1)
        gaps = find_gaps([sample(s, s) for s in (500, 501, 3, 4)])
        self.assertEqual(len(gaps), 1)
        self.assertEqual(gaps[0].missing, 0)
        self.assertIn("backwards", gaps[0].describe())

    def test_time_gaps_for_partial_samples(self) -> None:
        ts = [0, 400, 900, 2500, 2900, 4000]
        gaps = find_gaps([sample(None, t, partial=True) for t in ts])
        self.assertEqual([(g.t_ms, g.duration_ms) for g in gaps], [(900, 1600), (2900, 1100)])
        g = GapTracker()
        for t in ts:
            g.add(sample(None, t))
        self.assertIsNone(g.footer()["dropped"])

    def test_writer_to_stream_and_nan(self) -> None:
        buf = io.StringIO()
        w = RunWriter(buf, {"type": "header", "divider": 2})
        w.write(sample(0, 0))
        w.write(sample(4, 40))
        footer = w.close()
        self.assertEqual((footer["gaps"], footer["dropped"]), (1, 1))
        with self.assertRaises(ValueError):
            RunWriter(io.StringIO(), {"type": "header"}).write(sample(1, 1, x=float("nan")))

    def test_gzip_roundtrip(self) -> None:
        path = self.tmp / "z.jsonl.gz"
        with RunWriter(path, {"type": "header", "source": "sim"}) as w:
            for i in range(50):
                w.write(sample(i, i * 10))
        self.assertEqual(path.read_bytes()[:2], b"\x1f\x8b")
        run = Run.load(path)
        self.assertEqual((len(run.samples), run.footer["samples"]), (50, 50))

    def test_split_log_text(self) -> None:
        self.assertEqual(split_log_text("[NoseDown] Pitch 61.2 deg"), ("NoseDown", "Pitch 61.2 deg"))
        self.assertEqual(split_log_text("plain\n"), ("", "plain"))


if __name__ == "__main__":
    unittest.main()
