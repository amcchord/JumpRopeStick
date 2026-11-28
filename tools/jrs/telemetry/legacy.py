"""Convert pre-protocol log captures (e.g. ``telemetry/legacy/*.raw.log``) to JSONL.

Implements ``docs/telemetry.md`` section "Legacy logs":

* exact duplicate lines (overlapping web-log captures) are removed, then lines
  are stably sorted by ``t_ms``;
* ``IMU``, ``NoseDown BAL:`` and ``Drive PPM`` lines become ``partial`` samples
  with standard field names (degrees converted to radians) plus the legacy-only
  fields ``bal_nom_l_rad``, ``bal_nom_r_rad``, ``bal_sens``, ``ppm_l_us``, ``ppm_r_us``;
* NoseDown / SelfRight state-machine messages become ``mode_change`` events
  (plus ``balance_engaged`` / ``balance_lost`` / ``tip_timeout`` where the line
  says so), with mode names from the schema enum;
* everything else becomes ``log`` records.

Samples also get a best-effort ``mode`` inferred by replaying the state-machine
messages (assumed ``idle`` before the first one).

Log line format (``main/debug_log.cpp``): ``[%8lu] %-5s [%-10s] %s``.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any, Iterable

from ..schema import Schema, default_schema, round_value
from .records import make_header

LINE = re.compile(r"^\[\s*(\d+)\]\s+([A-Z]+)\s+\[([^\]]*)\]\s?(.*)$")
NUM = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+|nan|inf))"
IMU = re.compile(
    rf"pitch={NUM} deg\s+accel=\({NUM},{NUM},{NUM}\)\s+gyro=\({NUM},{NUM},{NUM}\)\s+flip=(\w+)"
)
BAL = re.compile(
    rf"BAL: pitch={NUM} err={NUM} pid={NUM} (?:t|ramp)={NUM}% nomL={NUM} nomR={NUM} armL={NUM} armR={NUM} sens={NUM}"
)
DRIVE = re.compile(rf"PPM L={NUM}us R={NUM}us\s+drive L={NUM} R={NUM}")
DEG_NOSE_DOWN = re.compile(rf"(?:pitch|noseDown)(?: was|=)?\s*{NUM} deg|Pitch {NUM} deg")

LEGACY_FIELDS: dict[str, dict[str, str]] = {
    "bal_nom_l_rad": {"unit": "rad", "desc": "Legacy: nominal (ramped) left arm balance pose before PID offset"},
    "bal_nom_r_rad": {"unit": "rad", "desc": "Legacy: nominal (ramped) right arm balance pose before PID offset"},
    "bal_sens": {"unit": "", "desc": "Legacy: total arm gain-scheduling sensitivity used to distribute the PID output"},
    "ppm_l_us": {"unit": "us", "desc": "Legacy: left wheel PPM pulse width"},
    "ppm_r_us": {"unit": "us", "desc": "Legacy: right wheel PPM pulse width"},
}

# (tag, regex on text) -> (new mode, extra event name or None)
TRANSITIONS: list[tuple[str, re.Pattern[str], str, str | None]] = [
    ("NoseDown", re.compile(r"^Starting from upside-down"), "nd_self_right", None),
    ("NoseDown", re.compile(r"^Starting\b"), "nd_tipping", None),
    ("NoseDown", re.compile(r"^Self-right complete"), "nd_tipping", None),
    ("NoseDown", re.compile(r"^Pitch .* confirmed"), "nd_balancing", "balance_engaged"),
    ("NoseDown", re.compile(r"^Lost balance"), "nd_tipping", "balance_lost"),
    ("NoseDown", re.compile(r"^Exiting\b"), "nd_exiting", None),
    ("NoseDown", re.compile(r"^Exit complete"), "idle", None),
    ("NoseDown", re.compile(r"^Timeout\b"), "idle", "tip_timeout"),
    ("NoseDown", re.compile(r"^Aborted\b"), "idle", None),
    ("SelfRight", re.compile(r"^Starting\b"), "self_right_prep", None),
    ("SelfRight", re.compile(r"^Pushing\b"), "self_right_push", None),
    ("SelfRight", re.compile(r"^Done\b"), "idle", None),
    ("SelfRight", re.compile(r"^Aborted\b"), "idle", None),
]

NOTES = (
    "Legacy web-log capture. Partial samples (IMU ~2 Hz, BAL ~4 Hz while balancing, Drive ~2 Hz), no seq; "
    "sample mode inferred from NoseDown/SelfRight lines (idle before the first). Pitch is atan2-wrapped to +-pi."
)


def _rad(deg: float) -> float:
    return round_value(math.radians(deg))  # type: ignore[no-any-return]


def _f(x: str) -> float:
    return float(x)


@dataclass
class LegacyResult:
    header: dict[str, Any]
    records: list[dict[str, Any]]  # samples / events / logs in time order (no header/footer)
    stats: dict[str, int] = field(default_factory=dict)

    @property
    def samples(self) -> list[dict[str, Any]]:
        return [r for r in self.records if r["type"] == "sample"]

    @property
    def events(self) -> list[dict[str, Any]]:
        return [r for r in self.records if r["type"] == "event"]

    @property
    def logs(self) -> list[dict[str, Any]]:
        return [r for r in self.records if r["type"] == "log"]


def parse_lines(lines: Iterable[str]) -> tuple[list[tuple[int, str, str, str]], dict[str, int]]:
    """Dedupe + sort. Returns ``[(t_ms, level, tag, text)]`` and counters."""
    seen: set[str] = set()
    parsed: list[tuple[int, int, str, str, str]] = []
    stats = {"lines_in": 0, "duplicates_removed": 0, "unparsed": 0}
    last_t = 0
    for i, raw in enumerate(lines):
        line = raw.rstrip("\r\n")
        if not line.strip():
            continue
        stats["lines_in"] += 1
        key = line.rstrip()
        if key in seen:
            stats["duplicates_removed"] += 1
            continue
        seen.add(key)
        m = LINE.match(line)
        if m:
            last_t = int(m.group(1))
            parsed.append((last_t, i, m.group(2), m.group(3).strip(), m.group(4).strip()))
        else:
            stats["unparsed"] += 1
            parsed.append((last_t, i, "", "", line.strip()))
    parsed.sort(key=lambda x: (x[0], x[1]))
    return [(t, lvl, tag, text) for t, _, lvl, tag, text in parsed], stats


def convert_legacy(
    lines: Iterable[str],
    schema: Schema | None = None,
    *,
    source_file: str = "",
    created_utc: str | None = None,
    initial_mode: str = "idle",
) -> LegacyResult:
    """Convert legacy log lines to JSONL records (see module docstring)."""
    schema = schema or default_schema()
    entries, stats = parse_lines(lines)
    records: list[dict[str, Any]] = []
    mode = initial_mode
    index = 0
    used: dict[str, None] = {}

    def sample(t: int, values: dict[str, Any], mode_name: str) -> dict[str, Any]:
        rec: dict[str, Any] = {"type": "sample", "t_ms": t, "mode": mode_name}
        rec.update(values)
        rec["partial"] = True
        for k in values:
            used.setdefault(k, None)
        return rec

    def event(t: int, name: str, a: float, b: float, text: str, extra: dict[str, Any] | None = None) -> None:
        nonlocal index
        index += 1
        rec: dict[str, Any] = {"type": "event", "index": index, "t_ms": t, "name": name,
                               "a": round_value(a), "b": round_value(b)}
        if text:
            rec["text"] = text[:120]
        if extra:
            rec.update(extra)
        records.append(rec)

    for t, level, tag, text in entries:
        if tag == "IMU" and (m := IMU.search(text)):
            p, ax, ay, az, gx, gy, gz, flip = m.groups()
            values = {
                "flags": ["upside_down"] if flip.upper() == "YES" else [],
                "pitch_rad": _rad(_f(p)),
                "pitch_rate_rad_s": _rad(_f(gz)),
                "accel_x_g": round_value(_f(ax)),
                "accel_y_g": round_value(_f(ay)),
                "accel_z_g": round_value(_f(az)),
                "gyro_x_dps": round_value(_f(gx)),
                "gyro_y_dps": round_value(_f(gy)),
                "gyro_z_dps": round_value(_f(gz)),
            }
            records.append(sample(t, values, mode))
            stats["imu"] = stats.get("imu", 0) + 1
        elif tag == "NoseDown" and (m := BAL.search(text)):
            p, err, pid, ramp, noml, nomr, arml, armr, sens = (float(x) for x in m.groups())
            values = {
                "pitch_rad": _rad(p),
                "bal_err_rad": round_value(err),
                "bal_out_rad": round_value(pid),
                "bal_ramp": round_value(ramp / 100.0),
                "arm_l_tgt_rad": round_value(arml),
                "arm_r_tgt_rad": round_value(armr),
                "bal_nom_l_rad": round_value(noml),
                "bal_nom_r_rad": round_value(nomr),
                "bal_sens": round_value(sens),
            }
            if mode != "nd_balancing":  # BAL lines only print while balancing
                stats["bal_outside_balancing"] = stats.get("bal_outside_balancing", 0) + 1
            records.append(sample(t, values, "nd_balancing"))
            stats["bal"] = stats.get("bal", 0) + 1
        elif tag == "Drive" and (m := DRIVE.search(text)):
            pl, pr, dl, dr = (float(x) for x in m.groups())
            values = {"drive_l": round_value(dl), "drive_r": round_value(dr), "ppm_l_us": int(pl), "ppm_r_us": int(pr)}
            records.append(sample(t, values, mode))
            stats["drive"] = stats.get("drive", 0) + 1
        else:
            hit = next(((new, extra) for tg, rx, new, extra in TRANSITIONS if tg == tag and rx.search(text)), None)
            if hit is None:
                records.append({"type": "log", "t_ms": t, "level": level, "tag": tag, "text": text})
                continue
            new, extra = hit
            if extra:
                dm = DEG_NOSE_DOWN.search(text)
                deg = next((float(g) for g in dm.groups() if g is not None), math.nan) if dm else math.nan
                # Legacy messages print the nose-down angle (positive = nose down); pitch is its negative.
                event(t, extra, _rad(-deg) if math.isfinite(deg) else 0.0, 0.0, f"[{tag}] {text}")
            if new != mode:
                old_v = schema.enum_value("mode", mode)
                new_v = schema.enum_value("mode", new)
                event(t, "mode_change", float(old_v), float(new_v), "" if extra else f"[{tag}] {text}",
                      {"old": mode, "new": new})
                mode = new

    fields = {name: info for name, info in schema.field_info().items() if name in used or name in ("t_ms", "mode")}
    for name in LEGACY_FIELDS:
        if name in used:
            fields[name] = LEGACY_FIELDS[name]
    stats["samples"] = sum(1 for r in records if r["type"] == "sample")
    stats["events"] = sum(1 for r in records if r["type"] == "event")
    stats["logs"] = sum(1 for r in records if r["type"] == "log")
    header = make_header(
        schema,
        "legacy-log",
        robot={},
        sample_rate_hz=None,
        notes=NOTES,
        fields=fields,
        created_utc=created_utc,
        extra={
            "sample_rate_hz": None,  # irregular log lines, no fixed rate
            "legacy": {"source_file": source_file, **{k: stats[k] for k in ("lines_in", "duplicates_removed", "unparsed")}},
        },
    )
    return LegacyResult(header, records, stats)
