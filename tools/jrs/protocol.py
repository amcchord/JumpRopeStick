"""JRS link protocol v1: message header, type codes, and every payload struct.

Python mirror of ``shared/jrs_protocol/include/jrs/protocol.h`` (the header is
the source of truth; ``docs/protocol.md`` is the prose spec). Every payload is
a dataclass whose fields carry their ``struct`` format code, so sizes and
offsets can be cross-checked against the compiled C++ structs.

Example::

    msg = make(MsgType.ACTION, ActionPayload(action=Action.BALANCE_START), seq=7)
    wire = msg.encode()
    back = Message.decode(wire)
    act = back.body(ActionPayload)
"""

from __future__ import annotations

import dataclasses
import enum
import struct
from dataclasses import dataclass, field
from typing import Any, ClassVar, TypeVar

from .errors import ProtocolError

PROTOCOL_VERSION = 1
MAX_MESSAGE = 512
HEADER_SIZE = 4
MAX_PAYLOAD = MAX_MESSAGE - HEADER_SIZE
MIN_LINK_MTU = 160
REBOOT_MAGIC = 0x21544252  # "RBT!"
TELEMETRY_BLOB_MAGIC = 0x3154524A  # "JRT1" little-endian
# Seqs 0xFF00-0xFFFF are reserved for messages the Core2 bridge originates (its 1 Hz
# BRIDGE_STATUS, BRIDGE_LOG, on-screen E-STOP ACTIONs, GET_INFO on connect). Robot replies
# to those carry the same seq. Hosts allocate seqs 1..0xFEFF and never treat a reply with
# seq >= BRIDGE_SEQ_BASE as the answer to their own request.
BRIDGE_SEQ_BASE = 0xFF00
HOST_SEQ_MAX = BRIDGE_SEQ_BASE - 1

BLE_SERVICE_UUID = "4A520001-B1E5-4C0A-9F3E-6D6A72730000"
BLE_RX_CHAR_UUID = "4A520002-B1E5-4C0A-9F3E-6D6A72730000"
BLE_TX_CHAR_UUID = "4A520003-B1E5-4C0A-9F3E-6D6A72730000"
BLE_NAME_PREFIX = "JRS-"


class HeaderFlag(enum.IntFlag):
    """``MsgHeader.flags`` bits."""

    REPLY = 0x01
    REPLAY = 0x02
    LAST = 0x04


class MsgType(enum.IntEnum):
    """Message type codes (``jrs::MsgType`` without the ``MSG_`` prefix)."""

    # host -> robot
    PING = 0x01
    GET_INFO = 0x02
    HEARTBEAT = 0x03
    STREAM_CONFIG = 0x04
    GAMEPAD = 0x05
    ACTION = 0x06
    ARM_TARGET = 0x07
    DRIVE = 0x08
    PARAM_GET = 0x09
    PARAM_SET = 0x0A
    PARAM_LIST = 0x0B
    PARAM_STORE = 0x0C
    MARK = 0x0D
    DUMP = 0x0E
    DUMP_CANCEL = 0x0F
    SCHEMA_GET = 0x10
    REBOOT = 0x11
    EVENTS_GET = 0x12
    OTA_BEGIN = 0x18
    OTA_DATA = 0x19
    OTA_END = 0x1A
    OTA_ABORT = 0x1B
    # robot -> host
    PONG = 0x41
    INFO = 0x42
    ACK = 0x43
    TELEM = 0x44
    EVENT = 0x45
    LOG = 0x46
    PARAM_VALUE = 0x47
    DUMP_DATA = 0x48
    DUMP_END = 0x49
    SCHEMA_CHUNK = 0x4A
    OTA_STATUS = 0x4B
    STATUS = 0x4C
    # host -> bridge
    BRIDGE_GET_STATUS = 0x80
    BRIDGE_CONNECT = 0x81
    BRIDGE_DISCONNECT = 0x82
    BRIDGE_SCAN = 0x83
    # bridge -> host
    BRIDGE_STATUS = 0xC0
    BRIDGE_LOG = 0xC1
    BRIDGE_SCAN_RESULT = 0xC2
    BRIDGE_ACK = 0xC3


def is_robot_bound(t: int) -> bool:
    return 0x01 <= t <= 0x3F


def is_robot_origin(t: int) -> bool:
    return 0x40 <= t <= 0x7F


def is_bridge_command(t: int) -> bool:
    return 0x80 <= t <= 0xBF


def is_bridge_origin(t: int) -> bool:
    return t >= 0xC0


class Status(enum.IntEnum):
    """ACK / OTA status codes."""

    OK = 0
    BAD_LENGTH = 1
    BAD_ARG = 2
    BUSY = 3
    NOT_ALLOWED = 4
    UNKNOWN_TYPE = 5
    FAILED = 6
    NOT_CONNECTED = 7
    ESTOPPED = 8
    UNKNOWN_PARAM = 9
    TIMEOUT = 10


class Action(enum.IntEnum):
    """ACTION ids."""

    NONE = 0
    ESTOP = 1
    CLEAR_ESTOP = 2
    RELEASE = 3
    BALANCE_START = 4
    BALANCE_STOP = 5
    SELF_RIGHT = 6
    ARMS_HOME = 7
    SET_ZERO = 8
    MOTORS_OFF = 9
    BALANCE_ARM_OFFSET = 10
    WIFI_ENABLE = 11


# Actions that take the control lease and are rejected while e-stopped.
MOTION_ACTIONS = frozenset(
    {
        Action.BALANCE_START,
        Action.BALANCE_STOP,
        Action.SELF_RIGHT,
        Action.ARMS_HOME,
        Action.SET_ZERO,
        Action.BALANCE_ARM_OFFSET,
    }
)

# Fire-and-forget commands that take/refresh the lease.
MOTION_TYPES = frozenset({MsgType.HEARTBEAT, MsgType.GAMEPAD, MsgType.ARM_TARGET, MsgType.DRIVE})


class FieldType(enum.IntEnum):
    U8 = 1
    I8 = 2
    U16 = 3
    I16 = 4
    U32 = 5
    I32 = 6
    F32 = 7


class ParamStoreOp(enum.IntEnum):
    SAVE = 0
    LOAD = 1
    DEFAULTS = 2


class ParamFlag(enum.IntFlag):
    PERSIST = 0x01
    READONLY = 0x02
    INTEGER = 0x04


class LogLevel(enum.IntEnum):
    ERROR = 1
    WARN = 2
    INFO = 3
    DEBUG = 4


class BridgeLinkState(enum.IntEnum):
    IDLE = 0
    SCANNING = 1
    CONNECTING = 2
    CONNECTED = 3


def _enum_name(enum_cls: type[enum.IntEnum], value: int) -> str:
    try:
        return enum_cls(value).name
    except ValueError:
        return f"0x{value:02X}"


def msg_type_name(t: int) -> str:
    """Human-readable message type, e.g. ``"PARAM_SET"``."""
    return _enum_name(MsgType, t)


def status_name(s: int) -> str:
    """Human-readable status code, e.g. ``"ESTOPPED"``."""
    return _enum_name(Status, s)


def parse_action(value: str | int) -> Action | int:
    """Accept ``4``, ``"4"``, ``"balance_start"``, ``"BALANCE-START"``, ``"ACT_BALANCE_START"``.

    Numeric ids unknown to this host version are passed through as ``int`` (newer firmware).
    """
    if isinstance(value, int) or (isinstance(value, str) and value.strip().isdigit()):
        n = int(value)
        if not 0 <= n <= 255:
            raise ValueError(f"action id {n} out of range")
        try:
            return Action(n)
        except ValueError:
            return n
    text = value.strip()
    key = text.upper().replace("-", "_")
    if key.startswith("ACT_"):
        key = key[4:]
    try:
        return Action[key]
    except KeyError:
        names = ", ".join(a.name.lower() for a in Action if a)
        raise ValueError(f"unknown action {value!r}; known: {names}") from None


# -----------------------------------------------------------------------------
# Payload structs
# -----------------------------------------------------------------------------


def fld(fmt: str, default: Any = 0, *, c: str | None = None) -> Any:
    """Declare a wire field: ``fmt`` is a ``struct`` code; ``c`` is the C++ member name if different.

    ``Ns`` fields are ``str`` when the default is a ``str`` (NUL-padded char
    arrays) and ``bytes`` otherwise (``uint8_t[N]``).
    """
    return field(default=default, metadata={"fmt": fmt, "c": c})


P = TypeVar("P", bound="Payload")

_STRUCT_CACHE: dict[type, struct.Struct] = {}


class Payload:
    """Base class for packed little-endian payload structs."""

    C_NAME: ClassVar[str] = ""

    @classmethod
    def wire_fields(cls) -> list[dataclasses.Field[Any]]:
        return [f for f in dataclasses.fields(cls) if "fmt" in f.metadata]  # type: ignore[arg-type]

    @classmethod
    def wire_struct(cls) -> struct.Struct:
        s = _STRUCT_CACHE.get(cls)
        if s is None:
            s = struct.Struct("<" + "".join(f.metadata["fmt"] for f in cls.wire_fields()))
            _STRUCT_CACHE[cls] = s
        return s

    @classmethod
    def wire_size(cls) -> int:
        return cls.wire_struct().size

    @classmethod
    def layout(cls) -> list[tuple[str, int, str]]:
        """``[(c_member_name, offset, fmt), ...]`` in declaration order."""
        out = []
        prefix = "<"
        for f in cls.wire_fields():
            out.append((f.metadata["c"] or f.name, struct.calcsize(prefix), f.metadata["fmt"]))
            prefix += f.metadata["fmt"]
        return out

    def pack(self) -> bytes:
        values = []
        for f in self.wire_fields():
            v = getattr(self, f.name)
            if isinstance(v, str):
                v = v.encode("utf-8")
            elif isinstance(v, float) and f.metadata["fmt"] != "f":
                v = int(v)
            values.append(v)
        try:
            return self.wire_struct().pack(*values)
        except struct.error as exc:
            raise ProtocolError(f"cannot pack {type(self).__name__}: {exc}") from exc

    @classmethod
    def unpack(cls: type[P], data: bytes, offset: int = 0) -> P:
        s = cls.wire_struct()
        if len(data) - offset < s.size:
            raise ProtocolError(f"{cls.__name__} needs {s.size} bytes, got {len(data) - offset}")
        raw = s.unpack_from(data, offset)
        kwargs = {}
        for f, v in zip(cls.wire_fields(), raw):
            if isinstance(f.default, str) and isinstance(v, bytes):
                v = v.split(b"\x00", 1)[0].decode("utf-8", "replace")
            kwargs[f.name] = v
        return cls(**kwargs)

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for f in self.wire_fields():
            if f.name.startswith("reserved"):
                continue
            v = getattr(self, f.name)
            out[f.name] = v.hex() if isinstance(v, bytes) else v
        return out


# ---- host -> robot ----------------------------------------------------------
@dataclass
class PingPayload(Payload):
    C_NAME: ClassVar[str] = "PingPayload"
    host_ms: int = fld("I")


@dataclass
class StreamConfigPayload(Payload):
    C_NAME: ClassVar[str] = "StreamConfigPayload"
    enable: int = fld("B")
    divider: int = fld("B", 1)
    logs: int = fld("B")
    reserved: int = fld("B")


@dataclass
class GamepadPayload(Payload):
    """Virtual gamepad (Bluepad32 ranges: sticks -512..512, triggers 0..1023)."""

    C_NAME: ClassVar[str] = "GamepadPayload"
    lx: int = fld("h")
    ly: int = fld("h")
    rx: int = fld("h")
    ry: int = fld("h")
    l2: int = fld("H")
    r2: int = fld("H")
    buttons: int = fld("H")
    misc: int = fld("B")
    dpad: int = fld("B")


@dataclass
class ActionPayload(Payload):
    C_NAME: ClassVar[str] = "ActionPayload"
    action: int = fld("B")
    reserved: bytes = fld("3s", b"\x00\x00\x00")
    arg0: float = fld("f", 0.0)
    arg1: float = fld("f", 0.0)


@dataclass
class ArmTargetPayload(Payload):
    C_NAME: ClassVar[str] = "ArmTargetPayload"
    left: float = fld("f", 0.0)
    right: float = fld("f", 0.0)


@dataclass
class DrivePayload(Payload):
    C_NAME: ClassVar[str] = "DrivePayload"
    left: float = fld("f", 0.0)
    right: float = fld("f", 0.0)


@dataclass
class ParamGetPayload(Payload):
    C_NAME: ClassVar[str] = "ParamGetPayload"
    id: int = fld("H")


@dataclass
class ParamSetPayload(Payload):
    C_NAME: ClassVar[str] = "ParamSetPayload"
    id: int = fld("H")
    reserved: int = fld("H")
    value: float = fld("f", 0.0)


@dataclass
class ParamStorePayload(Payload):
    C_NAME: ClassVar[str] = "ParamStorePayload"
    op: int = fld("B")


@dataclass
class MarkPayload(Payload):
    C_NAME: ClassVar[str] = "MarkPayload"
    code: int = fld("H")


@dataclass
class DumpPayload(Payload):
    C_NAME: ClassVar[str] = "DumpPayload"
    from_seq: int = fld("I")
    max_count: int = fld("I")


@dataclass
class SchemaGetPayload(Payload):
    C_NAME: ClassVar[str] = "SchemaGetPayload"
    offset: int = fld("I")


@dataclass
class RebootPayload(Payload):
    C_NAME: ClassVar[str] = "RebootPayload"
    magic: int = fld("I", REBOOT_MAGIC)


@dataclass
class EventsGetPayload(Payload):
    C_NAME: ClassVar[str] = "EventsGetPayload"
    since_index: int = fld("I")


@dataclass
class OtaBeginPayload(Payload):
    C_NAME: ClassVar[str] = "OtaBeginPayload"
    size: int = fld("I")
    sha256: bytes = fld("32s", b"\x00" * 32)


@dataclass
class OtaDataPayload(Payload):
    C_NAME: ClassVar[str] = "OtaDataPayload"
    offset: int = fld("I")


# ---- robot -> host ----------------------------------------------------------
@dataclass
class PongPayload(Payload):
    C_NAME: ClassVar[str] = "PongPayload"
    host_ms: int = fld("I")
    robot_ms: int = fld("I")


@dataclass
class InfoPayload(Payload):
    C_NAME: ClassVar[str] = "InfoPayload"
    protocol_version: int = fld("B", PROTOCOL_VERSION)
    reserved0: int = fld("B")
    sample_size: int = fld("H")
    schema_hash: int = fld("I")
    sample_rate_hz: int = fld("H")
    param_count: int = fld("H")
    ring_capacity: int = fld("I")
    ring_oldest_seq: int = fld("I")
    ring_newest_seq: int = fld("I")
    uptime_ms: int = fld("I")
    link_mtu: int = fld("H")
    reset_reason: int = fld("B")
    ota_state: int = fld("B")
    fw_version: str = fld("32s", "")
    build_date: str = fld("16s", "")
    name: str = fld("16s", "")

    @property
    def schema_hash_hex(self) -> str:
        return f"{self.schema_hash:08X}"

    def to_dict(self) -> dict[str, Any]:
        d = super().to_dict()
        d["schema_hash"] = self.schema_hash_hex
        return d


@dataclass
class AckPayload(Payload):
    C_NAME: ClassVar[str] = "AckPayload"
    for_type: int = fld("B")
    status: int = fld("B")
    reserved: int = fld("H")
    value: int = fld("i")


@dataclass
class TelemHeader(Payload):
    C_NAME: ClassVar[str] = "TelemHeader"
    count: int = fld("B")
    reserved: int = fld("B")
    sample_size: int = fld("H")


@dataclass
class EventPayload(Payload):
    C_NAME: ClassVar[str] = "EventPayload"
    index: int = fld("I")
    t_ms: int = fld("I")
    code: int = fld("H")
    reserved: int = fld("H")
    a: float = fld("f", 0.0)
    b: float = fld("f", 0.0)


@dataclass
class LogPayload(Payload):
    C_NAME: ClassVar[str] = "LogPayload"
    t_ms: int = fld("I")
    level: int = fld("B", LogLevel.INFO)


@dataclass
class ParamValuePayload(Payload):
    C_NAME: ClassVar[str] = "ParamValuePayload"
    id: int = fld("H")
    count: int = fld("H")
    value: float = fld("f", 0.0)
    min: float = fld("f", 0.0)
    max: float = fld("f", 0.0)
    default: float = fld("f", 0.0, c="def")
    flags: int = fld("B")
    name: str = fld("24s", "")
    unit: str = fld("8s", "")


@dataclass
class DumpEndPayload(Payload):
    C_NAME: ClassVar[str] = "DumpEndPayload"
    count: int = fld("I")
    first_seq: int = fld("I")
    last_seq: int = fld("I")
    status: int = fld("B")


@dataclass
class SchemaChunkHeader(Payload):
    C_NAME: ClassVar[str] = "SchemaChunkHeader"
    offset: int = fld("I")
    total: int = fld("I")


@dataclass
class OtaStatusPayload(Payload):
    C_NAME: ClassVar[str] = "OtaStatusPayload"
    received: int = fld("I")
    status: int = fld("B")


@dataclass
class StatusPayload(Payload):
    C_NAME: ClassVar[str] = "StatusPayload"
    t_ms: int = fld("I")
    free_heap: int = fld("I")
    min_free_heap: int = fld("I")
    free_psram: int = fld("I")
    wifi_ip: int = fld("I")
    wifi_rssi: int = fld("b")
    wifi_state: int = fld("B")
    gamepads: int = fld("B")
    motors: int = fld("B")
    loop_hz: int = fld("H")
    mode: int = fld("B")
    lease: int = fld("B")
    telem_dropped: int = fld("I")

    @property
    def wifi_ip_str(self) -> str:
        """``wifi_ip`` is network byte order stored in a little-endian u32."""
        b = self.wifi_ip.to_bytes(4, "little")
        return ".".join(str(x) for x in b) if self.wifi_ip else ""


@dataclass
class TelemetryBlobHeader(Payload):
    """Header of ``GET /api/telemetry`` responses (24 bytes)."""

    C_NAME: ClassVar[str] = "TelemetryBlobHeader"
    magic: int = fld("I", TELEMETRY_BLOB_MAGIC)
    schema_hash: int = fld("I")
    sample_size: int = fld("H")
    reserved: int = fld("H")
    count: int = fld("I")
    oldest_seq: int = fld("I")
    newest_seq: int = fld("I")


# ---- bridge -----------------------------------------------------------------
@dataclass
class BridgeStatusPayload(Payload):
    C_NAME: ClassVar[str] = "BridgeStatusPayload"
    state: int = fld("B")
    rssi: int = fld("b")
    mtu: int = fld("H")
    addr: bytes = fld("6s", b"\x00" * 6)
    protocol_version: int = fld("B", PROTOCOL_VERSION)
    reserved: int = fld("B")
    uptime_ms: int = fld("I")
    to_robot: int = fld("I")
    from_robot: int = fld("I")
    dropped: int = fld("I")
    crc_errors: int = fld("I")
    robot_name: str = fld("16s", "")

    @property
    def addr_str(self) -> str:
        """BLE address MSB first, ``AA:BB:CC:DD:EE:FF`` (wire order is LSB first)."""
        return ":".join(f"{b:02X}" for b in reversed(self.addr))

    @property
    def state_name(self) -> str:
        return _enum_name(BridgeLinkState, self.state).lower()

    def to_dict(self) -> dict[str, Any]:
        d = super().to_dict()
        d["addr"] = self.addr_str
        d["state"] = self.state_name
        return d


@dataclass
class BridgeScanResultPayload(Payload):
    C_NAME: ClassVar[str] = "BridgeScanResultPayload"
    addr: bytes = fld("6s", b"\x00" * 6)
    rssi: int = fld("b")


ALL_PAYLOADS: tuple[type[Payload], ...] = (
    PingPayload,
    StreamConfigPayload,
    GamepadPayload,
    ActionPayload,
    ArmTargetPayload,
    DrivePayload,
    ParamGetPayload,
    ParamSetPayload,
    ParamStorePayload,
    MarkPayload,
    DumpPayload,
    SchemaGetPayload,
    RebootPayload,
    EventsGetPayload,
    OtaBeginPayload,
    OtaDataPayload,
    PongPayload,
    InfoPayload,
    AckPayload,
    TelemHeader,
    EventPayload,
    LogPayload,
    ParamValuePayload,
    DumpEndPayload,
    SchemaChunkHeader,
    OtaStatusPayload,
    StatusPayload,
    TelemetryBlobHeader,
    BridgeStatusPayload,
    BridgeScanResultPayload,
)

# Fixed payload struct for each message type (None = empty / tail only).
PAYLOAD_FOR_TYPE: dict[int, type[Payload] | None] = {
    MsgType.PING: PingPayload,
    MsgType.GET_INFO: None,
    MsgType.HEARTBEAT: None,
    MsgType.STREAM_CONFIG: StreamConfigPayload,
    MsgType.GAMEPAD: GamepadPayload,
    MsgType.ACTION: ActionPayload,
    MsgType.ARM_TARGET: ArmTargetPayload,
    MsgType.DRIVE: DrivePayload,
    MsgType.PARAM_GET: ParamGetPayload,
    MsgType.PARAM_SET: ParamSetPayload,
    MsgType.PARAM_LIST: ParamGetPayload,
    MsgType.PARAM_STORE: ParamStorePayload,
    MsgType.MARK: MarkPayload,
    MsgType.DUMP: DumpPayload,
    MsgType.DUMP_CANCEL: None,
    MsgType.SCHEMA_GET: SchemaGetPayload,
    MsgType.REBOOT: RebootPayload,
    MsgType.EVENTS_GET: EventsGetPayload,
    MsgType.OTA_BEGIN: OtaBeginPayload,
    MsgType.OTA_DATA: OtaDataPayload,
    MsgType.OTA_END: None,
    MsgType.OTA_ABORT: None,
    MsgType.PONG: PongPayload,
    MsgType.INFO: InfoPayload,
    MsgType.ACK: AckPayload,
    MsgType.TELEM: TelemHeader,
    MsgType.EVENT: EventPayload,
    MsgType.LOG: LogPayload,
    MsgType.PARAM_VALUE: ParamValuePayload,
    MsgType.DUMP_DATA: TelemHeader,
    MsgType.DUMP_END: DumpEndPayload,
    MsgType.SCHEMA_CHUNK: SchemaChunkHeader,
    MsgType.OTA_STATUS: OtaStatusPayload,
    MsgType.STATUS: StatusPayload,
    MsgType.BRIDGE_GET_STATUS: None,
    MsgType.BRIDGE_CONNECT: None,
    MsgType.BRIDGE_DISCONNECT: None,
    MsgType.BRIDGE_SCAN: None,
    MsgType.BRIDGE_STATUS: BridgeStatusPayload,
    MsgType.BRIDGE_LOG: LogPayload,
    MsgType.BRIDGE_SCAN_RESULT: BridgeScanResultPayload,
    MsgType.BRIDGE_ACK: AckPayload,
}


def ota_chunk_for_mtu(mtu: int) -> int:
    """Max OTA data bytes per OTA_DATA message for an ATT MTU (mirror of ``otaChunkForMtu``).

    Capped so the message never exceeds MAX_MESSAGE (517 -> 504).
    """
    overhead = 3 + HEADER_SIZE + OtaDataPayload.wire_size()
    if mtu <= overhead:
        return 0
    return min(mtu - overhead, MAX_MESSAGE - HEADER_SIZE - OtaDataPayload.wire_size())


# -----------------------------------------------------------------------------
# Messages
# -----------------------------------------------------------------------------
_HEADER = struct.Struct("<BBH")


@dataclass
class Message:
    """One protocol message: 4-byte header + payload bytes (fixed struct + optional tail)."""

    type: int
    flags: int = 0
    seq: int = 0
    payload: bytes = b""

    def encode(self) -> bytes:
        total = HEADER_SIZE + len(self.payload)
        if total > MAX_MESSAGE:
            raise ProtocolError(f"message too large ({total} > {MAX_MESSAGE})")
        return _HEADER.pack(self.type & 0xFF, self.flags & 0xFF, self.seq & 0xFFFF) + bytes(self.payload)

    @classmethod
    def decode(cls, data: bytes) -> "Message":
        if len(data) < HEADER_SIZE:
            raise ProtocolError(f"message too short ({len(data)} bytes)")
        t, flags, seq = _HEADER.unpack_from(data, 0)
        return cls(t, flags, seq, bytes(data[HEADER_SIZE:]))

    @property
    def type_name(self) -> str:
        return msg_type_name(self.type)

    @property
    def is_reply(self) -> bool:
        return bool(self.flags & HeaderFlag.REPLY)

    @property
    def is_last(self) -> bool:
        return bool(self.flags & HeaderFlag.LAST)

    def body(self, cls: type[P]) -> P:
        """Unpack the fixed payload struct ``cls``."""
        return cls.unpack(self.payload)

    def tail(self, fixed: type[Payload] | int | None = None) -> bytes:
        """Bytes after the fixed payload struct (``fixed`` = struct class or its size)."""
        if fixed is None:
            fixed = PAYLOAD_FOR_TYPE.get(self.type)
        n = fixed if isinstance(fixed, int) else (fixed.wire_size() if fixed else 0)
        return self.payload[n:]

    def tail_text(self, fixed: type[Payload] | int | None = None) -> str:
        return self.tail(fixed).split(b"\x00", 1)[0].decode("utf-8", "replace")

    def __repr__(self) -> str:
        return f"Message({self.type_name}, flags=0x{self.flags:02X}, seq={self.seq}, len={len(self.payload)})"


def make(
    msg_type: int,
    payload: Payload | bytes | None = None,
    tail: bytes | str = b"",
    *,
    seq: int = 0,
    flags: int = 0,
) -> Message:
    """Build a :class:`Message` from a payload struct and optional tail bytes/text."""
    body = payload.pack() if isinstance(payload, Payload) else bytes(payload or b"")
    if isinstance(tail, str):
        tail = tail.encode("utf-8")
    return Message(int(msg_type), int(flags), int(seq), body + bytes(tail))


def decode_payload(msg: Message) -> tuple[Payload | None, bytes]:
    """Unpack the fixed struct registered for ``msg.type`` and return ``(struct, tail)``."""
    cls = PAYLOAD_FOR_TYPE.get(msg.type)
    if cls is None:
        return None, msg.payload
    return cls.unpack(msg.payload), msg.payload[cls.wire_size() :]


def split_telem(msg: Message) -> tuple[TelemHeader, list[bytes]]:
    """Split a TELEM / DUMP_DATA message into its header and raw sample byte strings."""
    hdr = TelemHeader.unpack(msg.payload)
    body = msg.payload[TelemHeader.wire_size() :]
    size = hdr.sample_size
    if size <= 0:
        raise ProtocolError("TELEM sample_size is 0")
    count = min(hdr.count, len(body) // size)
    return hdr, [body[i * size : (i + 1) * size] for i in range(count)]


def build_telem(samples: list[bytes], sample_size: int, msg_type: int = MsgType.TELEM, **kw: Any) -> Message:
    """Pack raw samples into a TELEM (or DUMP_DATA) message."""
    hdr = TelemHeader(count=len(samples), sample_size=sample_size)
    return make(msg_type, hdr, b"".join(samples), **kw)


def describe(msg: Message) -> str:
    """One-line human description of a message (debugging aid)."""
    try:
        body, tail = decode_payload(msg)
    except ProtocolError as exc:
        return f"{msg!r} <{exc}>"
    parts = [msg.type_name, f"seq={msg.seq}"]
    if msg.flags:
        parts.append(f"flags={HeaderFlag(msg.flags)!r}")
    if body is not None:
        parts.append(str(body.to_dict()))
    if tail and msg.type not in (MsgType.TELEM, MsgType.DUMP_DATA, MsgType.OTA_DATA, MsgType.SCHEMA_CHUNK):
        parts.append(repr(tail.decode("utf-8", "replace")))
    elif tail:
        parts.append(f"+{len(tail)}B")
    return " ".join(parts)
