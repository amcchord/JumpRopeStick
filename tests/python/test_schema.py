"""Telemetry schema: hash, layout, sample codec, cache."""

from __future__ import annotations

import json
import re
import unittest

from helpers import SCHEMA_H, SCHEMA_JSON, TempDirMixin

from jrs.errors import SchemaError
from jrs.schema import Schema, SchemaCache, canonical_json, default_schema, fnv1a32, round_value


def header_constant(name: str) -> str:
    m = re.search(rf"constexpr \w+ {name} = (0x[0-9A-Fa-f]+|\d+)u?;", SCHEMA_H.read_text())
    assert m, name
    return m.group(1)


def header_schema_json() -> str:
    text = SCHEMA_H.read_text()
    block = text[text.index("SCHEMA_JSON[] =") : text.index("constexpr size_t SCHEMA_JSON_LEN")]
    parts = re.findall(r'"((?:[^"\\]|\\.)*)"', block)
    return "".join(parts).replace('\\"', '"').replace("\\\\", "\\")


class SchemaHashTest(unittest.TestCase):
    def test_hash_matches_generated_header(self) -> None:
        s = default_schema()
        self.assertEqual(s.hash, int(header_constant("SCHEMA_HASH"), 16))
        self.assertEqual(s.hash_hex, header_constant("SCHEMA_HASH")[2:].upper())

    def test_canonical_json_matches_header(self) -> None:
        s = default_schema()
        self.assertEqual(s.canonical_json(), header_schema_json())
        self.assertEqual(len(s.canonical_json()), int(header_constant("SCHEMA_JSON_LEN")))
        self.assertEqual(fnv1a32(header_schema_json().encode()), s.hash)

    def test_sizes(self) -> None:
        s = default_schema()
        self.assertEqual(s.sample_size, int(header_constant("SAMPLE_SIZE")))
        self.assertEqual(len(s.fields), int(header_constant("FIELD_COUNT")))
        self.assertEqual(s.sample_rate_hz, int(header_constant("SAMPLE_RATE_HZ")))
        self.assertEqual(s.version, int(header_constant("SCHEMA_VERSION")))
        self.assertEqual(s.fields[0].name, "seq")  # WiFi poller relies on seq being first

    def test_hash_is_key_order_independent(self) -> None:
        data = json.loads(SCHEMA_JSON.read_text())
        reordered = dict(reversed(list(data.items())))
        self.assertEqual(Schema(reordered).hash, default_schema().hash)
        changed = dict(data, description="changed")
        self.assertNotEqual(Schema(changed).hash, default_schema().hash)
        self.assertEqual(canonical_json(data), canonical_json(reordered))


class SampleCodecTest(unittest.TestCase):
    def setUp(self) -> None:
        self.s = default_schema()

    def test_roundtrip_with_names(self) -> None:
        rec = {"seq": 1200, "t_ms": 12001, "mode": "nd_balancing", "input": "link",
               "flags": ["gamepad_connected", "link_connected", "can_ok"], "pitch_rad": -1.5612345,
               "arm_l_temp_c": -3, "stick_lx": -512, "vbus_v": 24.1}
        raw = self.s.encode(rec)
        self.assertEqual(len(raw), 130)
        back = self.s.decode(raw)
        self.assertEqual(list(back)[:7], ["type", "seq", "t_ms", "mode", "input", "flags", "loop_max_us"])
        self.assertEqual(back["type"], "sample")
        self.assertEqual(back["mode"], "nd_balancing")
        self.assertEqual(back["input"], "link")
        self.assertEqual(back["flags"], ["gamepad_connected", "link_connected", "can_ok"])
        self.assertEqual(back["pitch_rad"], -1.5612)
        self.assertEqual(back["arm_l_temp_c"], -3)
        self.assertEqual(back["stick_lx"], -512)
        self.assertEqual(back["vbus_v"], 24.1)
        self.assertEqual(self.s.encode(back), self.s.encode({**rec, "pitch_rad": -1.5612}))

    def test_raw_values_and_unknowns(self) -> None:
        raw = self.s.encode({"mode": 77, "flags": (1 << 15) | 1})
        rec = self.s.decode(raw)
        self.assertEqual(rec["mode"], 77)  # unknown enum stays numeric
        self.assertEqual(rec["flags"], ["upside_down", "bit15"])
        self.assertEqual(self.s.decode_raw(raw)["flags"], 0x8001)
        with self.assertRaises(SchemaError):
            self.s.encode({"mode": "dancing"})
        with self.assertRaises(SchemaError):
            self.s.encode({"flags": ["nope"]})
        with self.assertRaises(SchemaError):
            self.s.decode(b"\x00" * 129)

    def test_lookups(self) -> None:
        self.assertEqual(self.s.mode_name(22), "nd_balancing")
        self.assertEqual(self.s.enum_value("mode", "estop"), 90)
        self.assertEqual(self.s.event_name(2), "mode_change")
        self.assertEqual(self.s.event_code("mark"), 11)
        self.assertEqual(self.s.event_name(999), "event_999")
        self.assertEqual(self.s.flag_bits(["estop", "can_ok"]), (1 << 4) | (1 << 10))
        self.assertIn("pitch_rad", self.s.field_info())

    def test_round_value(self) -> None:
        self.assertEqual(round_value(1.23456789), 1.2346)
        self.assertEqual(round_value(-0.00001), 0.0)
        self.assertIsNone(round_value(float("nan")))
        self.assertIsNone(round_value(float("inf")))
        self.assertEqual(round_value(7), 7)


class SchemaCacheTest(TempDirMixin):
    def test_put_get(self) -> None:
        data = json.loads(SCHEMA_JSON.read_text())
        data["fields"].append({"name": "extra_x", "type": "f32", "unit": "", "desc": "test"})
        other = Schema(data)
        self.assertEqual(other.sample_size, 134)
        cache = SchemaCache(self.tmp, default_schema())
        self.assertIsNone(cache.get(other.hash))
        cache.put(other)
        self.assertTrue((self.tmp / f"{other.hash_hex}.json").exists())
        fresh = SchemaCache(self.tmp)
        self.assertEqual(fresh.get(other.hash).sample_size, 134)
        self.assertIs(cache.get(default_schema().hash), default_schema())

    def test_malformed(self) -> None:
        with self.assertRaises(SchemaError):
            Schema({"fields": [{"name": "x", "type": "f64"}]})
        with self.assertRaises(SchemaError):
            Schema.load(self.tmp / "missing.json")


if __name__ == "__main__":
    unittest.main()
