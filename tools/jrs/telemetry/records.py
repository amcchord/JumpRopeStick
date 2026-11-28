"""Turn protocol messages into JSONL records (``docs/telemetry.md``)."""

from __future__ import annotations

import datetime as _dt
from typing import Any, Iterable, Mapping

from ..protocol import EventPayload, LogLevel, LogPayload, Message, MsgType, StatusPayload, split_telem
from ..schema import Schema, round_value

FORMAT = "jrs-telemetry"


def utc_now() -> str:
    return _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def event_record(schema: Schema, ev: EventPayload, text: str = "") -> dict[str, Any]:
    rec: dict[str, Any] = {
        "type": "event",
        "index": ev.index,
        "t_ms": ev.t_ms,
        "name": schema.event_name(ev.code),
        "a": round_value(ev.a),
        "b": round_value(ev.b),
    }
    if text:
        rec["text"] = text
    if rec["name"] == "mode_change":
        rec["old"] = schema.mode_name(int(ev.a))
        rec["new"] = schema.mode_name(int(ev.b))
    return rec


def split_log_text(line: str) -> tuple[str, str]:
    """``"[NoseDown] Pitch ..."`` -> ``("NoseDown", "Pitch ...")``."""
    line = line.rstrip("\r\n")
    if line.startswith("[") and "]" in line:
        tag, _, rest = line[1:].partition("]")
        return tag.strip(), rest.strip()
    return "", line.strip()


def level_name(level: int) -> str:
    try:
        return LogLevel(level).name
    except ValueError:
        return str(level)


def log_record(log: LogPayload, line: str) -> dict[str, Any]:
    tag, text = split_log_text(line)
    return {"type": "log", "t_ms": log.t_ms, "level": level_name(log.level), "tag": tag, "text": text}


def status_record(st: StatusPayload, schema: Schema) -> dict[str, Any]:
    d = st.to_dict()
    d["mode"] = schema.mode_name(st.mode)
    d["wifi_ip"] = st.wifi_ip_str
    return {"type": "status", **d}


def message_records(schema: Schema, msg: Message) -> list[dict[str, Any]]:
    """Decode TELEM / DUMP_DATA / EVENT / LOG / STATUS into JSONL-style records."""
    t = msg.type
    if t in (MsgType.TELEM, MsgType.DUMP_DATA):
        hdr, samples = split_telem(msg)
        if hdr.sample_size != schema.sample_size:
            return [{"type": "error", "error": f"sample_size {hdr.sample_size} != schema {schema.sample_size}"}]
        return [schema.decode(s) for s in samples]
    if t == MsgType.EVENT:
        return [event_record(schema, msg.body(EventPayload), msg.tail_text(EventPayload))]
    if t in (MsgType.LOG, MsgType.BRIDGE_LOG):
        rec = log_record(msg.body(LogPayload), msg.tail_text(LogPayload))
        if t == MsgType.BRIDGE_LOG:
            rec["source"] = "bridge"
        return [rec]
    if t == MsgType.STATUS:
        return [status_record(msg.body(StatusPayload), schema)]
    return []


def make_header(
    schema: Schema,
    source: str,
    *,
    robot: Mapping[str, Any] | None = None,
    sample_rate_hz: float | None = None,
    notes: str | None = None,
    params: Mapping[str, float] | None = None,
    fields: Mapping[str, Mapping[str, str]] | None = None,
    created_utc: str | None = None,
    extra: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Build a JSONL ``header`` record."""
    hdr: dict[str, Any] = {
        "type": "header",
        "format": FORMAT,
        "version": schema.version,
        "schema_hash": schema.hash_hex,
        "source": source,
        "created_utc": created_utc or utc_now(),
        "robot": dict(robot or {}),
        "sample_rate_hz": schema.sample_rate_hz if sample_rate_hz is None else sample_rate_hz,
        "fields": dict(fields) if fields is not None else schema.field_info(),
    }
    if notes:
        hdr["notes"] = notes
    if params:
        hdr["params"] = {k: round_value(float(v), 6) for k, v in params.items()}
    if extra:
        hdr.update(extra)
    return hdr


def records_to_samples(records: Iterable[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    return [r for r in records if r.get("type") == "sample"]
