"""JumpRopeStick host tools: control the robot, run experiments, flash OTA, handle telemetry.

Quick start (``PYTHONPATH=tools``)::

    import jrs
    with jrs.Robot.connect(via="sim") as robot:      # "ble" (Core2 bridge) or "wifi" (host=...)
        print(robot.info().fw_version)
        for rec in robot.stream(seconds=1):
            ...

CLI: ``python -m jrs --help``. Specs: docs/protocol.md, docs/telemetry.md.
"""

from .client import Param, Recorder, Robot
from .errors import (
    JrsError,
    LinkError,
    LinkTimeout,
    NotSupported,
    OtaError,
    ProtocolError,
    RobotError,
    SchemaError,
)
from .lease import LeaseKeeper
from .protocol import Action, MsgType, Status
from .schema import Schema, default_schema

__version__ = "0.1.0"

connect = Robot.connect

__all__ = [
    "Action",
    "JrsError",
    "LeaseKeeper",
    "LinkError",
    "LinkTimeout",
    "MsgType",
    "NotSupported",
    "OtaError",
    "Param",
    "ProtocolError",
    "Recorder",
    "Robot",
    "RobotError",
    "Schema",
    "SchemaError",
    "Status",
    "__version__",
    "connect",
    "default_schema",
]
