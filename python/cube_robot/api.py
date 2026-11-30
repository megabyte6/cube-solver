"""Simple function API for turning the cube's sides.

Wraps one shared `Robot` (the C++ executor child process) so callers only deal with sides and
directions:

    from cube_robot import api
    from cube_robot.api import Side, Direction

    api.start(dry_run=True)              # launch cube_solver, wait for READY
    api.rotate(Side.U)                   # U clockwise, quarter turn
    api.rotate("R", Direction.CCW)       # R'
    api.rotate("F", "half")              # F2
    api.rotate_many([("L", "cw"), ("D", "ccw")])   # one MOVE command: L D'
    api.stop()                           # QUIT: park motors, wait for exit

Every call blocks until the motors have stopped. Clockwise means clockwise when looking
straight at that side. Errors are the exceptions from cube_robot.robot (RobotError,
MotorFaultError, RobotTimeoutError, RobotProcessError).
"""

from __future__ import annotations

import os
from enum import Enum
from typing import Iterable, List, Optional, Sequence, Tuple, Union

from .robot import DEFAULT_EXECUTABLE, Robot, RobotProcessError, Timeouts

__all__ = [
    "Direction",
    "Side",
    "move_token",
    "robot",
    "rotate",
    "rotate_many",
    "start",
    "stop",
]


class Side(str, Enum):
    """The six sides, named by Singmaster face letter."""

    U = "U"  # up
    D = "D"  # down
    L = "L"  # left
    R = "R"  # right
    F = "F"  # front
    B = "B"  # back


class Direction(str, Enum):
    CW = "cw"      # quarter turn clockwise (looking at the side)
    CCW = "ccw"    # quarter turn counterclockwise
    HALF = "half"  # 180 degrees


_SUFFIX = {Direction.CW: "", Direction.CCW: "'", Direction.HALF: "2"}

SideLike = Union[Side, str]
DirectionLike = Union[Direction, str]

_robot: Optional[Robot] = None


def move_token(side: SideLike, direction: DirectionLike = Direction.CW) -> str:
    """Protocol move for a side and direction, e.g. ("R", "ccw") -> "R'".

    Raises ValueError for an unknown side or direction.
    """
    try:
        s = Side(side.upper() if isinstance(side, str) else side)
    except ValueError:
        raise ValueError(f"unknown side {side!r}; expected one of U D L R F B") from None
    try:
        d = Direction(direction.lower() if isinstance(direction, str) else direction)
    except ValueError:
        raise ValueError(f"unknown direction {direction!r}; expected cw, ccw or half") from None
    return s.value + _SUFFIX[d]


def start(
    path: Union[str, os.PathLike] = DEFAULT_EXECUTABLE,
    *,
    dry_run: bool = False,
    args: Sequence[str] = (),
    timeouts: Optional[Timeouts] = None,
) -> Robot:
    """Launch the executor and block until it is ready. Returns the underlying Robot."""
    global _robot
    if _robot is not None:
        raise RuntimeError("robot already started; call stop() first")
    _robot = Robot(path, args=[*(["--dry-run"] if dry_run else []), *args], timeouts=timeouts)
    return _robot


def stop() -> None:
    """Park the motors and shut the executor down. Safe to call when not started."""
    global _robot
    if _robot is not None:
        r, _robot = _robot, None
        r.close()


def robot() -> Robot:
    """The running Robot, e.g. to call solve() or ping()."""
    if _robot is None:
        raise RobotProcessError("robot not started; call start() first")
    return _robot


def rotate(side: SideLike, direction: DirectionLike = Direction.CW) -> None:
    """Turn one side and wait until the motors have stopped."""
    robot().move(move_token(side, direction))


def rotate_many(turns: Iterable[Tuple[SideLike, DirectionLike]]) -> List[str]:
    """Turn several sides in order, sent as one command. Returns the moves that were sent.

    All turns are checked before any motor moves.
    """
    moves = [move_token(s, d) for s, d in turns]
    if moves:
        robot().move(moves)
    return moves
