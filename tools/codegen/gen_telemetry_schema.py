#!/usr/bin/env python3
"""Generate the C++ telemetry header from shared/telemetry_schema.json.

The JSON schema is the single source of truth for the telemetry sample layout.
Both firmwares include the generated header; the Python host tools read the
JSON directly. Run this after editing the schema:

    python3 tools/codegen/gen_telemetry_schema.py          # regenerate
    python3 tools/codegen/gen_telemetry_schema.py --check  # CI / tests: fail if stale

Only the Python standard library is used.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SCHEMA_PATH = REPO / "shared" / "telemetry_schema.json"
HEADER_PATH = REPO / "shared" / "jrs_protocol" / "include" / "jrs" / "telemetry_schema.h"

# type name -> (C type, size, type code shared with protocol.h FieldType)
TYPES = {
    "u8": ("uint8_t", 1, 1),
    "i8": ("int8_t", 1, 2),
    "u16": ("uint16_t", 2, 3),
    "i16": ("int16_t", 2, 4),
    "u32": ("uint32_t", 4, 5),
    "i32": ("int32_t", 4, 6),
    "f32": ("float", 4, 7),
}

IDENT = re.compile(r"^[a-z][a-z0-9_]*$")


def canonical_json(schema: dict) -> str:
    """Compact, key-sorted JSON. Its FNV-1a hash identifies the schema."""
    return json.dumps(schema, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def fnv1a32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h ^= b
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def schema_hash(schema: dict) -> int:
    return fnv1a32(canonical_json(schema).encode("ascii"))


def validate(schema: dict) -> None:
    names = set()
    for f in schema["fields"]:
        if not IDENT.match(f["name"]):
            raise SystemExit(f"bad field name: {f['name']!r}")
        if f["name"] in names:
            raise SystemExit(f"duplicate field: {f['name']}")
        if f["type"] not in TYPES:
            raise SystemExit(f"bad type for {f['name']}: {f['type']}")
        names.add(f["name"])
    for enum_name, values in schema["enums"].items():
        for v in values.values():
            if not IDENT.match(v):
                raise SystemExit(f"bad enum value {enum_name}.{v}")
    for bit, name in schema["flags"].items():
        if not (0 <= int(bit) < 16) or not IDENT.match(name):
            raise SystemExit(f"bad flag {bit}={name}")
    for code, ev in schema["events"].items():
        if not IDENT.match(ev["name"]):
            raise SystemExit(f"bad event name {ev['name']}")


def c_string_literal(s: str, width: int = 100) -> str:
    """Split a string into adjacent C string literals."""
    out = []
    for i in range(0, len(s), width):
        chunk = s[i : i + width].replace("\\", "\\\\").replace('"', '\\"')
        out.append(f'    "{chunk}"')
    return "\n".join(out)


def generate(schema: dict) -> str:
    validate(schema)
    canon = canonical_json(schema)
    h = fnv1a32(canon.encode("ascii"))
    size = sum(TYPES[f["type"]][1] for f in schema["fields"])

    lines: list[str] = []
    w = lines.append
    w("// GENERATED FILE - DO NOT EDIT.")
    w("// Source: shared/telemetry_schema.json")
    w("// Regenerate: python3 tools/codegen/gen_telemetry_schema.py")
    w("#pragma once")
    w("")
    w("#include <stddef.h>")
    w("#include <stdint.h>")
    w("")
    w("namespace jrs {")
    w("namespace telemetry {")
    w("")
    w(f"constexpr uint32_t SCHEMA_VERSION = {schema['schema_version']};")
    w(f"constexpr uint32_t SCHEMA_HASH = 0x{h:08X}u;  // FNV-1a 32 of canonical schema JSON")
    w(f"constexpr uint32_t SAMPLE_RATE_HZ = {schema['sample_rate_hz']};")
    w(f"constexpr size_t SAMPLE_SIZE = {size};")
    w(f"constexpr size_t FIELD_COUNT = {len(schema['fields'])};")
    w("")
    w("#pragma pack(push, 1)")
    w("struct Sample {")
    for f in schema["fields"]:
        ctype = TYPES[f["type"]][0]
        unit = f" [{f['unit']}]" if f["unit"] else ""
        w(f"    {ctype:<9} {f['name']};  // {f['desc']}{unit}")
    w("};")
    w("#pragma pack(pop)")
    w(f'static_assert(sizeof(Sample) == SAMPLE_SIZE, "telemetry Sample size mismatch");')
    w("")

    # Enums
    for enum_name, values in schema["enums"].items():
        cname = "".join(p.capitalize() for p in enum_name.split("_"))
        w(f"enum {cname} : uint8_t {{")
        for k, v in sorted(values.items(), key=lambda kv: int(kv[0])):
            w(f"    {enum_name.upper()}_{v.upper()} = {int(k)},")
        w("};")
        w("")

    w("// Bit masks for Sample::flags")
    w("enum Flag : uint16_t {")
    for k, v in sorted(schema["flags"].items(), key=lambda kv: int(kv[0])):
        w(f"    FLAG_{v.upper()} = (1u << {int(k)}),")
    w("};")
    w("")

    w("// Event codes (EVENT message / JSONL type=event)")
    w("enum EventCode : uint16_t {")
    for k, ev in sorted(schema["events"].items(), key=lambda kv: int(kv[0])):
        w(f"    EV_{ev['name'].upper()} = {int(k)},  // {ev['desc']}")
    w("};")
    w("")

    w("// Field descriptor table (type codes match jrs::FieldType in protocol.h)")
    w("struct FieldDesc {")
    w("    const char* name;")
    w("    uint8_t type;")
    w("    uint16_t offset;")
    w("    const char* unit;")
    w("};")
    w("")
    w("inline constexpr FieldDesc FIELDS[FIELD_COUNT] = {")
    for f in schema["fields"]:
        code = TYPES[f["type"]][2]
        w(f'    {{"{f["name"]}", {code}, offsetof(Sample, {f["name"]}), "{f["unit"]}"}},')
    w("};")
    w("")
    w("// Canonical (compact, key-sorted) schema JSON; served over WiFi and the link.")
    w("inline constexpr char SCHEMA_JSON[] =")
    w(c_string_literal(canon) + ";")
    w(f"constexpr size_t SCHEMA_JSON_LEN = {len(canon)};")
    w("")
    w("}  // namespace telemetry")
    w("}  // namespace jrs")
    w("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="exit 1 if the generated header is out of date")
    args = ap.parse_args()

    schema = json.loads(SCHEMA_PATH.read_text())
    text = generate(schema)
    if args.check:
        current = HEADER_PATH.read_text() if HEADER_PATH.exists() else ""
        if current != text:
            print(f"{HEADER_PATH.relative_to(REPO)} is stale; run tools/codegen/gen_telemetry_schema.py", file=sys.stderr)
            return 1
        print("telemetry_schema.h is up to date")
        return 0
    HEADER_PATH.parent.mkdir(parents=True, exist_ok=True)
    HEADER_PATH.write_text(text)
    print(f"wrote {HEADER_PATH.relative_to(REPO)} (sample {sum(TYPES[f['type']][1] for f in schema['fields'])} bytes, hash 0x{schema_hash(schema):08X})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
