"""Cross-language check: compile a C++ helper against shared/jrs_protocol and compare with Python.

The helper source is generated from the Python struct definitions, so a field
that exists only on one side fails to compile (name mismatch) or fails the
size check (missing field). It prints JSON with sizeof/offsetof for every
payload struct and the telemetry Sample, each field's value after memcpy'ing
the Python-packed bytes into the C++ struct, and frames encoded by
``jrs::encodeFrame``. Skipped when no C++ compiler is available.
"""

from __future__ import annotations

import json
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

from helpers import INCLUDE
from test_protocol import sample_values

from jrs import protocol as p
from jrs.framing import crc16, encode_frame
from jrs.schema import default_schema

def f32(x: float) -> float:
    """Round-trip through float32 (C++ prints floats with %.9g, which is exact for float32)."""
    return struct.unpack("<f", struct.pack("<f", x))[0]


CXX = shutil.which("c++") or shutil.which("clang++") or shutil.which("g++")

PRELUDE = r"""
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "jrs/framing.h"
#include "jrs/protocol.h"
#include "jrs/telemetry_schema.h"
using namespace jrs;

static std::vector<uint8_t> unhex(const char* h) {
    std::vector<uint8_t> out;
    for (size_t i = 0; h[i] && h[i + 1]; i += 2) {
        unsigned v; sscanf(h + i, "%2x", &v); out.push_back((uint8_t)v);
    }
    return out;
}
static std::string hex(const uint8_t* d, size_t n) {
    std::string s = "\"";
    char b[3];
    for (size_t i = 0; i < n; i++) { snprintf(b, sizeof b, "%02x", d[i]); s += b; }
    return s + "\"";
}
static std::string val(unsigned char v) { return std::to_string((unsigned)v); }
static std::string val(signed char v) { return std::to_string((int)v); }
static std::string val(unsigned short v) { return std::to_string((unsigned)v); }
static std::string val(short v) { return std::to_string((int)v); }
static std::string val(unsigned int v) { return std::to_string(v); }
static std::string val(int v) { return std::to_string(v); }
static std::string val(float v) { char b[48]; snprintf(b, sizeof b, "%.9g", (double)v); return b; }
template <size_t N> static std::string val(const uint8_t (&a)[N]) { return hex(a, N); }
template <size_t N> static std::string val(const char (&a)[N]) { return hex((const uint8_t*)a, N); }
static bool first = true;
static void key(const char* k) { printf("%s\"%s\":", first ? "" : ",", k); first = false; }
static void frame(const char* name, const uint8_t* msg, size_t len) {
    uint8_t out[MAX_FRAME];
    size_t n = encodeFrame(msg, len, out, sizeof out);
    key(name); printf("{\"frame\":%s,\"crc\":%u}", hex(out, n).c_str(), (unsigned)crc16(msg, len));
}
"""


def struct_block(c_type: str, fields: list[tuple[str, int]], raw: bytes) -> str:
    """C++ that memcpy's ``raw`` into ``c_type`` and prints size + (offset, value) per field."""
    lines = [f'{{ {c_type} v; auto b = unhex("{raw.hex()}"); memcpy(&v, b.data(), sizeof v);',
             f'  key("{c_type}"); printf("{{\\"size\\":%zu,\\"fields\\":{{", sizeof({c_type}));']
    for i, (name, _) in enumerate(fields):
        sep = "," if i else ""
        lines.append(f'  printf("{sep}\\"{name}\\":[%zu,%s]", offsetof({c_type}, {name}), val(v.{name}).c_str());')
    lines.append('  printf("}}"); }')
    return "\n".join(lines)


RANGES = {"u8": (0, 255), "i8": (-128, 127), "u16": (0, 65535), "i16": (-32768, 32767),
          "u32": (0, 2**32 - 1), "i32": (-(2**31), 2**31 - 1)}


def sample_dict(k: int) -> dict[str, float | int]:
    """Distinctive in-range raw values for every schema field."""
    out: dict[str, float | int] = {}
    for i, f in enumerate(default_schema().fields):
        if f.is_float:
            out[f.name] = (i - 17) * 0.731 * k
        else:
            lo, hi = RANGES[f.type]
            out[f.name] = lo + (i * 37 * k + 11) % (hi - lo + 1)
    return out


def fixed_messages() -> dict[str, p.Message]:
    schema = default_schema()
    sample = sample_dict(1)
    sample.update({"flags": 0x0486, "mode": 22, "input": 2, "arm_l_temp_c": -5})
    zeros = schema.encode({"seq": 7})
    return {
        "ping": p.make(p.MsgType.PING, p.PingPayload(0x12345678), seq=7),
        "action": p.make(p.MsgType.ACTION, p.ActionPayload(action=p.Action.BALANCE_START, arg0=0.5, arg1=-1.25),
                         seq=0x1234),
        "param_value": p.make(p.MsgType.PARAM_VALUE, p.ParamValuePayload(id=1, count=19, value=1.2, min=0, max=10,
                              default=1.0, flags=1, name="nd.kp"), seq=3, flags=p.HeaderFlag.REPLY | p.HeaderFlag.LAST),
        "mark": p.make(p.MsgType.MARK, p.MarkPayload(code=2), "trial 7 start", seq=40),
        "telem": p.build_telem([schema.encode(sample), zeros, schema.encode(sample)], schema.sample_size, seq=65535),
        "ota_data_long_nonzero": p.make(p.MsgType.OTA_DATA, p.OtaDataPayload(offset=0x01010101),
                                        bytes(1 + (i % 255) for i in range(300)), seq=0x0101),
        "empty_heartbeat": p.make(p.MsgType.HEARTBEAT, seq=0),
    }


@unittest.skipIf(CXX is None, "no C++ compiler")
class CppCrossCheckTest(unittest.TestCase):
    result: dict = {}
    python_values: dict[str, p.Payload] = {}
    sample_raw: bytes = b""

    @classmethod
    def setUpClass(cls) -> None:
        schema = default_schema()
        blocks = []
        for c in p.ALL_PAYLOADS:
            obj = sample_values(c, 3)
            cls.python_values[c.C_NAME] = obj
            blocks.append(struct_block(c.C_NAME, [(n, o) for n, o, _ in c.layout()], obj.pack()))
        sample = sample_dict(3)
        sample.update({"flags": 0x1F0F, "mode": 22, "input": 2, "arm_l_temp_c": -12, "stick_lx": -512})
        cls.sample_raw = schema.encode(sample)
        blocks.append(struct_block("telemetry::Sample", [(f.name, f.offset) for f in schema.fields], cls.sample_raw))
        for name, msg in fixed_messages().items():
            raw = msg.encode()
            blocks.append(f'{{ auto m = unhex("{raw.hex()}"); frame("py_{name}", m.data(), m.size()); }}')
        # Messages built natively with buildMessage (independent of the Python encoder).
        blocks.append(r"""
{ uint8_t m[64]; PingPayload pp{0x12345678};
  size_t n = buildMessage(m, sizeof m, MSG_PING, 0, 7, &pp, sizeof pp); frame("cpp_ping", m, n); }
{ uint8_t m[64]; ActionPayload a{}; a.action = ACT_BALANCE_START; a.arg0 = 0.5f; a.arg1 = -1.25f;
  size_t n = buildMessage(m, sizeof m, MSG_ACTION, 0, 0x1234, &a, sizeof a); frame("cpp_action", m, n); }
{ uint8_t m[128]; ParamValuePayload v{}; v.id = 1; v.count = 19; v.value = 1.2f; v.min = 0; v.max = 10; v.def = 1.0f;
  v.flags = PF_PERSIST; copyFixedString(v.name, sizeof v.name, "nd.kp");
  size_t n = buildMessage(m, sizeof m, MSG_PARAM_VALUE, HF_REPLY | HF_LAST, 3, &v, sizeof v); frame("cpp_param_value", m, n); }
{ uint8_t m[64]; MarkPayload mk{2}; const char* t = "trial 7 start";
  size_t n = buildMessage(m, sizeof m, MSG_MARK, 0, 40, &mk, sizeof mk, t, strlen(t)); frame("cpp_mark", m, n); }
key("schema"); printf("{\"hash\":%u,\"sample_size\":%zu}", (unsigned)telemetry::SCHEMA_HASH, telemetry::SAMPLE_SIZE);
key("ota_chunk_517"); printf("%zu", otaChunkForMtu(517));
""")
        src = PRELUDE + "int main() {\n printf(\"{\");\n" + "\n".join(blocks) + '\n printf("}\\n");\n return 0;\n}\n'
        tmp = Path(tempfile.mkdtemp(prefix="jrs-cpp-"))
        try:
            (tmp / "dump.cpp").write_text(src)
            exe = tmp / "dump"
            build = subprocess.run([CXX, "-std=c++17", "-Wall", "-Wno-unused-function", f"-I{INCLUDE}",
                                    str(tmp / "dump.cpp"), "-o", str(exe)], capture_output=True, text=True)
            if build.returncode != 0:
                raise AssertionError("C++ helper failed to compile (Python/C++ field names differ?):\n" + build.stderr[-4000:])
            out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
            cls.result = json.loads(out)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_payload_sizes_offsets_values(self) -> None:
        for c in p.ALL_PAYLOADS:
            got = self.result[c.C_NAME]
            self.assertEqual(got["size"], c.wire_size(), c.C_NAME)
            raw = self.python_values[c.C_NAME].pack()
            back = c.unpack(raw)
            for (name, off, fmt), f in zip(c.layout(), c.wire_fields()):
                c_off, c_val = got["fields"][name]
                self.assertEqual(c_off, off, f"{c.C_NAME}.{name} offset")
                if fmt.endswith("s"):
                    size = int(fmt[:-1])
                    self.assertEqual(c_val, raw[off : off + size].hex(), f"{c.C_NAME}.{name}")
                elif fmt == "f":
                    self.assertEqual(f32(c_val), getattr(back, f.name), f"{c.C_NAME}.{name}")
                else:
                    self.assertEqual(c_val, getattr(back, f.name), f"{c.C_NAME}.{name}")

    def test_telemetry_sample(self) -> None:
        schema = default_schema()
        got = self.result["telemetry::Sample"]
        self.assertEqual(got["size"], schema.sample_size)
        raw = schema.decode_raw(self.sample_raw)
        for f in schema.fields:
            c_off, c_val = got["fields"][f.name]
            self.assertEqual(c_off, f.offset, f.name)
            self.assertEqual(f32(c_val) if f.is_float else c_val, raw[f.name], f.name)
        self.assertEqual(self.result["schema"], {"hash": schema.hash, "sample_size": schema.sample_size})

    def test_frames_match_cpp_encoder(self) -> None:
        for name, msg in fixed_messages().items():
            got = self.result[f"py_{name}"]
            self.assertEqual(got["frame"], encode_frame(msg.encode()).hex(), name)
            self.assertEqual(got["crc"], crc16(msg.encode()), name)

    def test_python_builder_matches_cpp_builder(self) -> None:
        msgs = fixed_messages()
        for name in ("ping", "action", "param_value", "mark"):
            self.assertEqual(self.result[f"cpp_{name}"]["frame"], encode_frame(msgs[name].encode()).hex(), name)

    def test_ota_chunk_note(self) -> None:
        # otaChunkForMtu(517) = 506 would build a 514-byte message (> MAX_MESSAGE); jrs.ota caps chunks at 504.
        self.assertEqual(self.result["ota_chunk_517"], p.ota_chunk_for_mtu(517))
        from jrs.ota import chunk_size_for

        class T:
            mtu = 517

        self.assertEqual(chunk_size_for(T()), p.MAX_MESSAGE - p.HEADER_SIZE - p.OtaDataPayload.wire_size())


if __name__ == "__main__":
    unittest.main()
