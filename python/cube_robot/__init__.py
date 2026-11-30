"""Python side of the cube robot.

Use cube_robot.api: start(), rotate(), submit_face(), solve(), stop(). The process and
stdin/stdout protocol layer (cube_robot._executor) is internal.
"""

from . import api
from ._executor import (
    DEFAULT_EXECUTABLE,
    MotorFaultError,
    RobotError,
    RobotException,
    RobotProcessError,
    RobotProtocolError,
    RobotTimeoutError,
    Timeouts,
)
from .api import Direction, Side

__all__ = [
    "DEFAULT_EXECUTABLE",
    "Direction",
    "MotorFaultError",
    "RobotError",
    "RobotException",
    "RobotProcessError",
    "RobotProtocolError",
    "RobotTimeoutError",
    "Side",
    "Timeouts",
    "api",
]
