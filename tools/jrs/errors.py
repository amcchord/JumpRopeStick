"""Exception hierarchy for the jrs host tools."""

from __future__ import annotations


class JrsError(Exception):
    """Base class for every error raised by the jrs package."""


class ProtocolError(JrsError):
    """A message or payload could not be encoded/decoded."""


class LinkError(JrsError):
    """The transport failed (port missing, HTTP error, link closed, ...)."""


class LinkTimeout(LinkError, TimeoutError):
    """No (complete) reply arrived in time."""


class NotSupported(JrsError):
    """The operation is not available on this transport."""


class SchemaError(JrsError):
    """The telemetry schema is missing, unknown, or does not match the data."""


class OtaError(JrsError):
    """A firmware update failed."""


class RobotError(JrsError):
    """The robot (or bridge) answered with a non-OK status code."""

    def __init__(self, status: int, for_type: int = 0, value: int = 0, message: str = "") -> None:
        from .protocol import msg_type_name, status_name

        self.status = status
        self.for_type = for_type
        self.value = value
        #: True when the Core2 bridge (not the robot) rejected the message.
        self.from_bridge = False
        text = message or f"{msg_type_name(for_type)} rejected: {status_name(status)}"
        super().__init__(text)

    @property
    def status_name(self) -> str:
        from .protocol import status_name

        return status_name(self.status)
