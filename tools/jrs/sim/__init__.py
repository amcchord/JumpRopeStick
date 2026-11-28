"""Simulated robot (and bridge) for offline testing of the whole host stack.

    from jrs.sim import SimTransport
    robot = jrs.Robot(SimTransport())       # or: jrs.Robot.connect(via="sim")
"""

from .bridge import FakeBridge
from .http_server import SimHttpServer
from .params import ParamDef, ParamStore, default_params
from .robot import SimRobot
from .transport import SimTransport

__all__ = [
    "FakeBridge",
    "ParamDef",
    "ParamStore",
    "SimHttpServer",
    "SimRobot",
    "SimTransport",
    "default_params",
]
