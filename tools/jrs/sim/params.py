"""Simulated runtime-parameter registry (mirrors the robot's ``PARAM_*`` semantics).

Defaults equal the historical ``main/config.h`` constants. Names and ids here
are the simulator's choice; the robot firmware owns the real registry, and host
code must look params up by name (``Robot.param("nd.kp")``), never by id.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ..protocol import ParamFlag, ParamValuePayload

P = ParamFlag.PERSIST
I = ParamFlag.INTEGER  # noqa: E741 - mirrors PF_INTEGER
RO = ParamFlag.READONLY


@dataclass
class ParamDef:
    id: int
    name: str
    default: float
    min: float
    max: float
    unit: str = ""
    flags: int = P
    value: float = field(default=0.0)

    def __post_init__(self) -> None:
        self.value = self.default

    def clamp(self, v: float) -> float:
        v = min(self.max, max(self.min, float(v)))
        if self.flags & ParamFlag.INTEGER:
            v = float(round(v))
        return v


def default_params() -> list[ParamDef]:
    """A realistic subset of the robot's registry."""
    return [
        ParamDef(1, "nd.kp", 1.0, 0.0, 10.0),
        ParamDef(2, "nd.ki", 0.1, 0.0, 5.0),
        ParamDef(3, "nd.kd", 1.5, 0.0, 10.0),
        ParamDef(4, "nd.out_limit", 0.8, 0.0, 2.0, "rad"),
        ParamDef(5, "nd.i_limit", 0.3, 0.0, 2.0, "rad*s"),
        ParamDef(6, "nd.setpoint", -1.5708, -3.1416, 0.0, "rad"),
        ParamDef(7, "nd.tip_l", -5.45, -6.5, 1.0, "rad"),
        ParamDef(8, "nd.tip_r", -1.05, -6.5, 1.0, "rad"),
        ParamDef(9, "nd.bal_l", -3.45, -6.5, 1.0, "rad"),
        ParamDef(10, "nd.bal_r", -3.45, -6.5, 1.0, "rad"),
        ParamDef(11, "nd.ramp_ms", 8000, 0, 30000, "ms", P | I),
        ParamDef(12, "nd.engage_deg", 60.0, 0.0, 90.0, "deg"),
        ParamDef(13, "nd.lost_deg", 30.0, 0.0, 90.0, "deg"),
        ParamDef(14, "nd.tip_timeout_ms", 8000, 1000, 30000, "ms", P | I),
        ParamDef(15, "nd.max_arm_offset", 0.5, 0.0, 2.0, "rad"),
        ParamDef(16, "drive.expo", 0.3, 0.0, 1.0),
        ParamDef(17, "drive.smoothing", 0.15, 0.0, 1.0),
        ParamDef(18, "link.lease_ms", 500, 100, 5000, "ms", P | I),
        ParamDef(19, "sys.sample_hz", 100, 100, 100, "Hz", RO | I),
    ]


class ParamStore:
    """Registry with SAVE / LOAD / DEFAULTS like the robot's settings manager."""

    def __init__(self, defs: list[ParamDef] | None = None) -> None:
        self.defs = defs or default_params()
        self.by_id = {p.id: p for p in self.defs}
        self.by_name = {p.name: p for p in self.defs}
        self._saved: dict[int, float] = {}

    def __len__(self) -> int:
        return len(self.defs)

    def get(self, name: str) -> float:
        return self.by_name[name].value

    def payload(self, p: ParamDef) -> ParamValuePayload:
        return ParamValuePayload(
            id=p.id, count=len(self.defs), value=p.value, min=p.min, max=p.max, default=p.default,
            flags=int(p.flags), name=p.name, unit=p.unit,
        )

    def save(self) -> None:
        self._saved = {p.id: p.value for p in self.defs if p.flags & ParamFlag.PERSIST}

    def load(self) -> None:
        for pid, v in self._saved.items():
            self.by_id[pid].value = v

    def defaults(self) -> None:
        for p in self.defs:
            p.value = p.default
