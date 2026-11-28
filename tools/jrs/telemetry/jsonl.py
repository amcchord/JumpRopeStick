"""JSONL run files: writer, reader, gap detection (``docs/telemetry.md``)."""

from __future__ import annotations

import gzip
import io
import json
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import IO, Any, Iterable, Iterator, Mapping

TIME_GAP_MS = 1000  # partial (legacy) samples: a pause this long counts as a gap


def open_text(path: str | os.PathLike[str], mode: str = "r") -> IO[str]:
    """Open a run file for text I/O; ``*.gz`` paths are (de)compressed transparently."""
    if str(path).endswith(".gz"):
        return gzip.open(path, mode + "t", encoding="utf-8")  # type: ignore[return-value]
    return open(path, mode, encoding="utf-8", buffering=1 if mode == "w" else -1)


def dumps(rec: Mapping[str, Any]) -> str:
    """Compact one-line JSON (NaN is never written; floats are pre-rounded)."""
    return json.dumps(rec, separators=(",", ":"), ensure_ascii=False, allow_nan=False)


@dataclass
class Gap:
    """A discontinuity in the sample stream."""

    t_ms: int | None  # time of the sample before the gap
    after_seq: int | None
    before_seq: int | None
    missing: int | None  # samples missing (seq-based) or None for time gaps
    duration_ms: int | None = None

    def describe(self, t0: int = 0) -> str:
        t = f"t={((self.t_ms or 0) - t0) / 1000:.2f}s"
        if self.after_seq is not None and self.before_seq is not None:
            if self.before_seq < self.after_seq:
                return f"{t} seq {self.after_seq}->{self.before_seq} (seq went backwards: reboot?)"
            return f"{t} seq {self.after_seq}->{self.before_seq} ({self.missing} missing)"
        return f"{t} no samples for {(self.duration_ms or 0) / 1000:.1f} s"


class GapTracker:
    """Counts seq gaps (step = stream divider) or, for seq-less samples, time gaps."""

    def __init__(self, step: int = 1, time_gap_ms: int = TIME_GAP_MS) -> None:
        self.step = max(1, step)
        self.time_gap_ms = time_gap_ms
        self.samples = 0
        self.first_seq: int | None = None
        self.last_seq: int | None = None
        self.first_t: int | None = None
        self.last_t: int | None = None
        self.dropped = 0
        self.gaps: list[Gap] = []

    def add(self, rec: Mapping[str, Any]) -> None:
        self.samples += 1
        t = rec.get("t_ms")
        seq = rec.get("seq")
        if isinstance(seq, int):
            if self.last_seq is not None and seq != self.last_seq + self.step:
                missing = max(0, (seq - self.last_seq) // self.step - 1) if seq > self.last_seq else 0
                self.dropped += missing
                self.gaps.append(Gap(self.last_t, self.last_seq, seq, missing))
            if self.first_seq is None:
                self.first_seq = seq
            self.last_seq = seq
        elif isinstance(t, int) and self.last_t is not None and t - self.last_t >= self.time_gap_ms:
            self.gaps.append(Gap(self.last_t, None, None, None, t - self.last_t))
        if isinstance(t, int):
            if self.first_t is None:
                self.first_t = t
            self.last_t = t

    def footer(self, **extra: Any) -> dict[str, Any]:
        has_seq = self.first_seq is not None
        rec: dict[str, Any] = {
            "type": "footer",
            "samples": self.samples,
            "first_seq": self.first_seq,
            "last_seq": self.last_seq,
            "gaps": len(self.gaps),
            "dropped": self.dropped if has_seq or not self.samples else None,
            "first_t_ms": self.first_t,
            "last_t_ms": self.last_t,
        }
        rec.update(extra)
        return rec


def find_gaps(samples: Iterable[Mapping[str, Any]], step: int = 1, time_gap_ms: int = TIME_GAP_MS) -> list[Gap]:
    """Gaps in a sample sequence (seq-based when samples carry ``seq``)."""
    g = GapTracker(step, time_gap_ms)
    for s in samples:
        g.add(s)
    return g.gaps


class RunWriter:
    """Write a JSONL run: header first, records, footer on :meth:`close` (``*.jsonl.gz`` = gzip).

    ``with RunWriter("telemetry/runs/x.jsonl", header) as w: w.write(rec)``
    """

    def __init__(self, target: str | os.PathLike[str] | IO[str], header: Mapping[str, Any], step: int = 1) -> None:
        if isinstance(target, (str, os.PathLike)):
            path = Path(target)
            path.parent.mkdir(parents=True, exist_ok=True)
            self._fh: IO[str] = open_text(path, "w")
            self._owns = True
            self.path: Path | None = path
        else:
            self._fh = target
            self._owns = False
            self.path = None
        self.header = dict(header)
        self.tracker = GapTracker(step=int(header.get("divider", step) or step))
        self.events = 0
        self.logs = 0
        self.footer: dict[str, Any] | None = None
        self._fh.write(dumps(self.header) + "\n")

    def write(self, rec: Mapping[str, Any]) -> None:
        kind = rec.get("type")
        if kind == "sample":
            self.tracker.add(rec)
        elif kind == "event":
            self.events += 1
        elif kind == "log":
            self.logs += 1
        elif kind in ("header", "footer"):
            return
        self._fh.write(dumps(rec) + "\n")

    def write_many(self, recs: Iterable[Mapping[str, Any]]) -> None:
        for r in recs:
            self.write(r)

    def close(self, **footer_extra: Any) -> dict[str, Any]:
        if self.footer is None:
            self.footer = self.tracker.footer(events=self.events, logs=self.logs, **footer_extra)
            self._fh.write(dumps(self.footer) + "\n")
            if self._owns:
                self._fh.close()
            else:
                self._fh.flush()
        return self.footer

    def __enter__(self) -> "RunWriter":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


def iter_records(source: str | os.PathLike[str] | IO[str]) -> Iterator[dict[str, Any]]:
    """Yield every JSON object in a JSONL file (blank and malformed lines are skipped)."""
    fh: IO[str]
    if isinstance(source, (str, os.PathLike)):
        fh = open_text(source)
        close = True
    else:
        fh, close = source, False
    try:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except ValueError:
                continue
            if isinstance(obj, dict):
                yield obj
    finally:
        if close:
            fh.close()


@dataclass
class Run:
    """A loaded JSONL run. Unknown record types land in :attr:`other`."""

    header: dict[str, Any] = field(default_factory=dict)
    samples: list[dict[str, Any]] = field(default_factory=list)
    events: list[dict[str, Any]] = field(default_factory=list)
    logs: list[dict[str, Any]] = field(default_factory=list)
    footer: dict[str, Any] | None = None
    other: list[dict[str, Any]] = field(default_factory=list)
    path: str = ""

    @classmethod
    def load(cls, source: str | os.PathLike[str] | IO[str]) -> "Run":
        run = cls(path=str(source) if isinstance(source, (str, os.PathLike)) else "")
        for rec in iter_records(source):
            kind = rec.get("type")
            if kind == "header" and not run.header:
                run.header = rec
            elif kind == "sample":
                run.samples.append(rec)
            elif kind == "event":
                run.events.append(rec)
            elif kind == "log":
                run.logs.append(rec)
            elif kind == "footer":
                run.footer = rec
            else:
                run.other.append(rec)
        return run

    @classmethod
    def from_text(cls, text: str) -> "Run":
        return cls.load(io.StringIO(text))

    @property
    def step(self) -> int:
        return int(self.header.get("divider", 1) or 1)

    def gaps(self) -> list[Gap]:
        return find_gaps(self.samples, self.step)

    def window(self, t0_ms: int, t1_ms: int) -> list[dict[str, Any]]:
        """Samples, events and logs with ``t0_ms <= t_ms < t1_ms``, in time order."""
        recs = [r for r in (*self.samples, *self.events, *self.logs) if t0_ms <= int(r.get("t_ms", -1)) < t1_ms]
        return sorted(recs, key=lambda r: int(r.get("t_ms", 0)))
