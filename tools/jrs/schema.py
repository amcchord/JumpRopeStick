"""Telemetry schema: load ``shared/telemetry_schema.json``, hash it, decode/encode samples.

The JSON schema is the single source of truth for the 100 Hz telemetry sample
(see ``docs/telemetry.md``). The hash is computed exactly like
``tools/codegen/gen_telemetry_schema.py`` (FNV-1a 32 over the canonical,
key-sorted, compact JSON), so it equals the C++ ``telemetry::SCHEMA_HASH``.
"""

from __future__ import annotations

import json
import math
import os
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping

from .errors import SchemaError

# schema type -> (struct code, size)
TYPE_CODES: dict[str, tuple[str, int]] = {
    "u8": ("B", 1),
    "i8": ("b", 1),
    "u16": ("H", 2),
    "i16": ("h", 2),
    "u32": ("I", 4),
    "i32": ("i", 4),
    "f32": ("f", 4),
}

FLOAT_DECIMALS = 4


def repo_root() -> Path:
    """The repository root (``tools/jrs/schema.py`` -> two levels up from ``tools``)."""
    return Path(__file__).resolve().parents[2]


def default_schema_path() -> Path:
    """``$JRS_SCHEMA`` if set, else ``<repo>/shared/telemetry_schema.json``."""
    env = os.environ.get("JRS_SCHEMA")
    if env:
        return Path(env)
    return repo_root() / "shared" / "telemetry_schema.json"


def canonical_json(schema: Mapping[str, Any]) -> str:
    """Compact, key-sorted JSON whose FNV-1a hash identifies the schema."""
    return json.dumps(schema, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def fnv1a32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h ^= b
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def schema_hash(schema: Mapping[str, Any]) -> int:
    return fnv1a32(canonical_json(schema).encode("ascii"))


def round_value(v: Any, decimals: int = FLOAT_DECIMALS) -> Any:
    """Round floats for JSONL (NaN/inf -> None, -0.0 -> 0.0); other values unchanged."""
    if isinstance(v, float):
        if math.isnan(v) or math.isinf(v):
            return None
        r = round(v, decimals)
        return 0.0 if r == 0 else r
    return v


@dataclass(frozen=True)
class FieldSpec:
    name: str
    type: str
    unit: str
    desc: str
    enum: str | None
    offset: int

    @property
    def is_float(self) -> bool:
        return self.type == "f32"


@dataclass(frozen=True)
class EventSpec:
    code: int
    name: str
    a: str
    b: str
    desc: str


class Schema:
    """A parsed telemetry schema with sample codecs."""

    def __init__(self, data: Mapping[str, Any]) -> None:
        self.data: dict[str, Any] = dict(data)
        try:
            self.hash: int = schema_hash(data)
            self.version: int = int(data.get("schema_version", 0))
            self.sample_rate_hz: int = int(data.get("sample_rate_hz", 100))
            fields = []
            fmt = "<"
            for f in data["fields"]:
                code, _ = TYPE_CODES[f["type"]]
                fields.append(
                    FieldSpec(
                        name=f["name"],
                        type=f["type"],
                        unit=f.get("unit", ""),
                        desc=f.get("desc", ""),
                        enum=f.get("enum"),
                        offset=struct.calcsize(fmt),
                    )
                )
                fmt += code
            self.fields: list[FieldSpec] = fields
            self.struct = struct.Struct(fmt)
            self.enums: dict[str, dict[int, str]] = {
                name: {int(k): v for k, v in values.items()} for name, values in data.get("enums", {}).items()
            }
            self.flags: dict[int, str] = {int(k): v for k, v in data.get("flags", {}).items()}
            self.events: dict[int, EventSpec] = {
                int(k): EventSpec(int(k), e["name"], e.get("a", ""), e.get("b", ""), e.get("desc", ""))
                for k, e in data.get("events", {}).items()
            }
        except (KeyError, TypeError, ValueError) as exc:
            raise SchemaError(f"malformed telemetry schema: {exc}") from exc
        self.field_by_name: dict[str, FieldSpec] = {f.name: f for f in self.fields}
        self._enum_values = {name: {v: k for k, v in m.items()} for name, m in self.enums.items()}
        self._flag_bits = {v: k for k, v in self.flags.items()}
        self._event_codes = {e.name: c for c, e in self.events.items()}

    # ---- construction -------------------------------------------------------
    @classmethod
    def load(cls, path: str | os.PathLike[str] | None = None) -> "Schema":
        """Load a schema file (default: the repository's ``shared/telemetry_schema.json``)."""
        p = Path(path) if path else default_schema_path()
        try:
            return cls(json.loads(p.read_text(encoding="utf-8")))
        except FileNotFoundError:
            raise SchemaError(f"telemetry schema not found: {p} (set JRS_SCHEMA)") from None

    @classmethod
    def from_json(cls, text: str | bytes) -> "Schema":
        return cls(json.loads(text))

    # ---- identity -----------------------------------------------------------
    @property
    def hash_hex(self) -> str:
        return f"{self.hash:08X}"

    @property
    def sample_size(self) -> int:
        return self.struct.size

    @property
    def field_names(self) -> list[str]:
        return [f.name for f in self.fields]

    def canonical_json(self) -> str:
        return canonical_json(self.data)

    # ---- enums / flags / events ----------------------------------------------
    def enum_name(self, enum: str, value: int) -> str | int:
        """Name for an enum value, or the integer if unknown."""
        return self.enums.get(enum, {}).get(int(value), int(value))

    def enum_value(self, enum: str, name: str | int) -> int:
        if isinstance(name, int):
            return name
        try:
            return self._enum_values[enum][name]
        except KeyError:
            if isinstance(name, str) and name.lstrip("-").isdigit():
                return int(name)
            raise SchemaError(f"unknown {enum} value {name!r}") from None

    def mode_name(self, value: int) -> str | int:
        return self.enum_name("mode", value)

    def flag_names(self, bits: int) -> list[str]:
        """Bitfield -> list of names (unknown bits become ``bitN``)."""
        out = []
        for bit in range(16):
            if bits & (1 << bit):
                out.append(self.flags.get(bit, f"bit{bit}"))
        return out

    def flag_bits(self, names: Iterable[str]) -> int:
        bits = 0
        for n in names:
            if n in self._flag_bits:
                bits |= 1 << self._flag_bits[n]
            elif n.startswith("bit") and n[3:].isdigit():
                bits |= 1 << int(n[3:])
            else:
                raise SchemaError(f"unknown flag {n!r}")
        return bits

    def event_name(self, code: int) -> str:
        ev = self.events.get(int(code))
        return ev.name if ev else f"event_{int(code)}"

    def event_code(self, name: str) -> int:
        try:
            return self._event_codes[name]
        except KeyError:
            raise SchemaError(f"unknown event {name!r}") from None

    # ---- samples --------------------------------------------------------------
    def decode_raw(self, data: bytes, offset: int = 0) -> dict[str, Any]:
        """Sample bytes -> ``{field: number}`` (wire values, no names, no rounding)."""
        if len(data) - offset < self.sample_size:
            raise SchemaError(f"sample needs {self.sample_size} bytes, got {len(data) - offset}")
        return dict(zip(self.field_names, self.struct.unpack_from(data, offset)))

    def to_record(self, raw: Mapping[str, Any], decimals: int = FLOAT_DECIMALS) -> dict[str, Any]:
        """Wire values -> JSONL ``sample`` record (enum names, flag lists, rounded floats).

        Key order: ``type, seq, t_ms, mode, input, flags`` then schema order.
        """
        rec: dict[str, Any] = {"type": "sample"}
        lead = [n for n in ("seq", "t_ms", "mode", "input", "flags") if n in raw]
        order = lead + [n for n in raw if n not in lead]
        for name in order:
            v = raw[name]
            spec = self.field_by_name.get(name)
            if spec is not None and spec.enum == "flags" and isinstance(v, int):
                v = self.flag_names(v)
            elif spec is not None and spec.enum and isinstance(v, int):
                v = self.enum_name(spec.enum, v)
            else:
                v = round_value(v, decimals)
            rec[name] = v
        return rec

    def decode(self, data: bytes, offset: int = 0) -> dict[str, Any]:
        """Sample bytes -> JSONL ``sample`` record."""
        return self.to_record(self.decode_raw(data, offset))

    def encode(self, values: Mapping[str, Any]) -> bytes:
        """Record or raw dict -> sample bytes. Missing fields are 0; names/flag lists accepted."""
        out = []
        for spec in self.fields:
            v = values.get(spec.name, 0)
            if v is None:
                v = 0
            if spec.enum == "flags" and not isinstance(v, int):
                v = self.flag_bits(v)
            elif spec.enum and not isinstance(v, int):
                v = self.enum_value(spec.enum, v)
            if spec.is_float:
                v = float(v)
            else:
                v = int(round(v)) if isinstance(v, float) else int(v)
            out.append(v)
        return self.struct.pack(*out)

    def field_info(self) -> dict[str, dict[str, str]]:
        """``{name: {"unit", "desc"}}`` for JSONL headers."""
        return {f.name: {"unit": f.unit, "desc": f.desc} for f in self.fields}


class SchemaCache:
    """Schemas fetched from robots, stored as ``<dir>/<HASH>.json``.

    ``directory=None`` keeps them in memory only. The repository schema is
    always known.
    """

    def __init__(self, directory: str | os.PathLike[str] | None = None, local: Schema | None = None) -> None:
        self.directory = Path(directory) if directory else None
        self._mem: dict[int, Schema] = {}
        if local is not None:
            self._mem[local.hash] = local

    @staticmethod
    def default_dir() -> Path:
        base = os.environ.get("JRS_CACHE") or os.path.join(os.path.expanduser("~"), ".cache", "jrs")
        return Path(base) / "schemas"

    def get(self, h: int) -> Schema | None:
        if h in self._mem:
            return self._mem[h]
        if self.directory:
            p = self.directory / f"{h:08X}.json"
            if p.exists():
                try:
                    s = Schema.load(p)
                except (SchemaError, ValueError):
                    return None
                if s.hash == h:
                    self._mem[h] = s
                    return s
        return None

    def put(self, schema: Schema) -> None:
        self._mem[schema.hash] = schema
        if self.directory:
            try:
                self.directory.mkdir(parents=True, exist_ok=True)
                (self.directory / f"{schema.hash_hex}.json").write_text(schema.canonical_json(), encoding="utf-8")
            except OSError:
                pass


_DEFAULT: Schema | None = None


def default_schema() -> Schema:
    """The repository schema (cached)."""
    global _DEFAULT
    if _DEFAULT is None:
        _DEFAULT = Schema.load()
    return _DEFAULT
