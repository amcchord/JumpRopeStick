"""Payload structs, message helpers, and agreement with protocol.h (parsed, no compiler needed)."""

from __future__ import annotations

import dataclasses
import re
import unittest

from helpers import PROTOCOL_H

from jrs import protocol as p
from jrs.errors import ProtocolError


def sample_values(cls: type[p.Payload], salt: int = 0) -> p.Payload:
    """An instance with distinctive, in-range values in every field."""
    kwargs = {}
    for i, f in enumerate(cls.wire_fields()):
        fmt = f.metadata["fmt"]
        n = i + 1 + salt
        if fmt.endswith("s"):
            size = int(fmt[:-1])
            if isinstance(f.default, str):
                kwargs[f.name] = ("x" * size + str(n))[: size - 1] if size > 2 else "a"
            else:
                kwargs[f.name] = bytes((n * 7 + k) % 256 for k in range(size))
        elif fmt == "f":
            kwargs[f.name] = n * 1.25 - 3.5
        elif fmt == "B":
            kwargs[f.name] = (n * 37) % 256
        elif fmt == "b":
            kwargs[f.name] = -((n * 13) % 128)
        elif fmt == "H":
            kwargs[f.name] = (n * 4099) % 65536
        elif fmt == "h":
            kwargs[f.name] = -((n * 3001) % 32768)
        elif fmt == "I":
            kwargs[f.name] = (n * 0x01020305) % 2**32
        elif fmt == "i":
            kwargs[f.name] = -((n * 0x00102030) % 2**31)
        else:
            raise AssertionError(fmt)
    return cls(**kwargs)


class HeaderAgreementTest(unittest.TestCase):
    """Parse protocol.h so drift is caught even where no C++ compiler exists."""

    text = PROTOCOL_H.read_text()

    def test_static_assert_sizes(self) -> None:
        sizes = dict(re.findall(r"static_assert\(sizeof\((\w+)\) == (\d+)", self.text))
        py = {c.C_NAME: c.wire_size() for c in p.ALL_PAYLOADS}
        for name, size in sizes.items():
            if name == "MsgHeader":
                self.assertEqual(int(size), p.HEADER_SIZE)
                continue
            self.assertIn(name, py, f"{name} missing in jrs.protocol")
            self.assertEqual(py[name], int(size), name)
        self.assertEqual(set(py), set(sizes) - {"MsgHeader"})

    def test_message_types(self) -> None:
        body = self.text[self.text.index("enum MsgType") :]
        body = body[: body.index("};")]
        found = {n: int(v, 16) for n, v in re.findall(r"MSG_(\w+) = 0x([0-9A-Fa-f]+)", body)}
        self.assertEqual(found, {m.name: m.value for m in p.MsgType})

    def test_status_action_flags(self) -> None:
        def enum(prefix: str, block: str) -> dict[str, int]:
            body = self.text[self.text.index(block) :]
            body = body[: body.index("};")]
            return {n: int(v, 0) for n, v in re.findall(rf"{prefix}(\w+) = (0x[0-9A-Fa-f]+|\d+)", body)}

        self.assertEqual(enum("ST_", "enum Status"), {s.name: s.value for s in p.Status})
        self.assertEqual(enum("ACT_", "enum Action"), {a.name: a.value for a in p.Action})
        self.assertEqual(enum("HF_", "enum HeaderFlags"), {f.name: f.value for f in p.HeaderFlag})
        self.assertEqual(enum("PF_", "enum ParamFlags"), {f.name: f.value for f in p.ParamFlag})
        self.assertEqual(enum("PSTORE_", "enum ParamStoreOp"), {f.name: f.value for f in p.ParamStoreOp})
        self.assertEqual(enum("LL_", "enum LogLevel"), {f.name: f.value for f in p.LogLevel})
        self.assertEqual(enum("BL_", "enum BridgeLinkState"), {f.name: f.value for f in p.BridgeLinkState})
        self.assertEqual(enum("FT_", "enum FieldType"), {f.name: f.value for f in p.FieldType})

    def test_constants(self) -> None:
        self.assertIn(f"PROTOCOL_VERSION = {p.PROTOCOL_VERSION};", self.text)
        self.assertIn(f"MAX_MESSAGE = {p.MAX_MESSAGE};", self.text)
        self.assertIn(f"MIN_LINK_MTU = {p.MIN_LINK_MTU};", self.text)
        self.assertIn(f"REBOOT_MAGIC = 0x{p.REBOOT_MAGIC:08X}u", self.text)
        self.assertIn(f"TELEMETRY_BLOB_MAGIC = 0x{p.TELEMETRY_BLOB_MAGIC:08X}u", self.text)
        self.assertIn(p.BLE_SERVICE_UUID, self.text)


class PayloadTest(unittest.TestCase):
    def test_every_payload_roundtrips(self) -> None:
        for cls in p.ALL_PAYLOADS:
            for salt in (0, 5):
                obj = sample_values(cls, salt)
                raw = obj.pack()
                self.assertEqual(len(raw), cls.wire_size(), cls.__name__)
                back = cls.unpack(raw)
                for f in cls.wire_fields():
                    a, b = getattr(obj, f.name), getattr(back, f.name)
                    if f.metadata["fmt"] == "f":
                        self.assertAlmostEqual(a, b, places=5, msg=f"{cls.__name__}.{f.name}")
                    else:
                        self.assertEqual(a, b, f"{cls.__name__}.{f.name}")

    def test_unpack_too_short(self) -> None:
        with self.assertRaises(ProtocolError):
            p.InfoPayload.unpack(b"\x00" * 95)

    def test_strings_truncate_and_strip(self) -> None:
        pv = p.ParamValuePayload(name="x" * 30, unit="rad")
        back = p.ParamValuePayload.unpack(pv.pack())
        self.assertEqual(back.name, "x" * 24)
        self.assertEqual(back.unit, "rad")

    def test_little_endian_layout(self) -> None:
        raw = p.AckPayload(for_type=0x43, status=8, value=-2).pack()
        self.assertEqual(raw, b"\x43\x08\x00\x00\xfe\xff\xff\xff")
        self.assertEqual(p.TelemetryBlobHeader().pack()[:4], b"JRT1")

    def test_layout_offsets(self) -> None:
        offs = {n: o for n, o, _ in p.InfoPayload.layout()}
        self.assertEqual(offs["fw_version"], 32)
        self.assertEqual(offs["name"], 80)
        self.assertEqual({n for n, _, _ in p.ParamValuePayload.layout()} >= {"def"}, True)


class MessageTest(unittest.TestCase):
    def test_encode_decode(self) -> None:
        m = p.make(p.MsgType.MARK, p.MarkPayload(code=3), "trial 7", seq=0xBEEF, flags=p.HeaderFlag.REPLY)
        raw = m.encode()
        self.assertEqual(raw[:4], b"\x0d\x01\xef\xbe")
        back = p.Message.decode(raw)
        self.assertEqual(back, m)
        self.assertEqual(back.body(p.MarkPayload).code, 3)
        self.assertEqual(back.tail_text(p.MarkPayload), "trial 7")
        self.assertTrue(back.is_reply)
        self.assertIn("MARK", p.describe(back))

    def test_too_large(self) -> None:
        with self.assertRaises(ProtocolError):
            p.make(p.MsgType.OTA_DATA, None, b"\x01" * 509).encode()
        with self.assertRaises(ProtocolError):
            p.Message.decode(b"\x01\x02")

    def test_decode_payload_registry(self) -> None:
        for t in p.MsgType:
            self.assertIn(t, p.PAYLOAD_FOR_TYPE, t.name)
        info = p.InfoPayload(fw_version="v1", name="JRS-1A2B")
        body, tail = p.decode_payload(p.make(p.MsgType.INFO, info))
        self.assertEqual(body, info)
        self.assertEqual(tail, b"")

    def test_telem_split_build(self) -> None:
        samples = [bytes([i]) * 130 for i in range(3)]
        m = p.build_telem(samples, 130, seq=9)
        self.assertEqual(len(m.encode()), 4 + 4 + 390)
        hdr, back = p.split_telem(m)
        self.assertEqual((hdr.count, hdr.sample_size), (3, 130))
        self.assertEqual(back, samples)

    def test_type_ranges(self) -> None:
        self.assertTrue(p.is_robot_bound(p.MsgType.PING))
        self.assertTrue(p.is_robot_origin(p.MsgType.STATUS))
        self.assertTrue(p.is_bridge_command(p.MsgType.BRIDGE_SCAN))
        self.assertTrue(p.is_bridge_origin(p.MsgType.BRIDGE_ACK))
        for t in p.MsgType:
            ranges = [p.is_robot_bound(t), p.is_robot_origin(t), p.is_bridge_command(t), p.is_bridge_origin(t)]
            self.assertEqual(sum(ranges), 1, t.name)

    def test_parse_action(self) -> None:
        self.assertEqual(p.parse_action("balance_start"), p.Action.BALANCE_START)
        self.assertEqual(p.parse_action("BALANCE-STOP"), p.Action.BALANCE_STOP)
        self.assertEqual(p.parse_action("ACT_ESTOP"), p.Action.ESTOP)
        self.assertEqual(p.parse_action("4"), p.Action.BALANCE_START)
        self.assertEqual(p.parse_action(9), p.Action.MOTORS_OFF)
        self.assertEqual(p.parse_action("200"), 200)  # unknown ids pass through
        with self.assertRaises(ValueError):
            p.parse_action("dance")
        with self.assertRaises(ValueError):
            p.parse_action(300)

    def test_names_and_chunks(self) -> None:
        self.assertEqual(p.status_name(8), "ESTOPPED")
        self.assertEqual(p.msg_type_name(0x99), "0x99")
        self.assertEqual(p.ota_chunk_for_mtu(517), 504)
        self.assertEqual(p.ota_chunk_for_mtu(247), 236)
        self.assertEqual(p.ota_chunk_for_mtu(11), 0)

    def test_dataclass_fields_have_formats(self) -> None:
        for cls in p.ALL_PAYLOADS:
            for f in dataclasses.fields(cls):
                self.assertIn("fmt", f.metadata, f"{cls.__name__}.{f.name}")


if __name__ == "__main__":
    unittest.main()
