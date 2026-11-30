"""Public API for the cube robot: turn sides, hand over the scanned faces, solve.

The C++ executor (solver + motors) runs as a child process behind this module; talking to it
over stdin/stdout is internal (cube_robot._executor).

    from cube_robot import api
    from cube_robot.api import Side, Direction

    api.start(dry_run=True)              # launch cube_solver, wait until it is ready

    api.submit_face("U", u_colors)       # what the camera sees on U right now
    api.rotate("R")                      # turn sides to bring others into view...
    api.submit_face("F", f_colors)       # ...and keep submitting faces as you see them
    ...                                  # until all six have been submitted
    moves = api.solve()                  # solve the cube and run the solution

    api.stop()                           # park the motors, shut the executor down

Each face is 9 colors in reading order (see submit_face). A face may be submitted at any time;
the API remembers every turn made since and works out where those stickers are when solve() is
called, so scanning can freely turn sides.

Every rotate/solve call blocks until the motors have stopped. Clockwise means clockwise when
looking straight at that side.
"""

from __future__ import annotations

import os
from enum import Enum
from typing import Iterable, List, Optional, Sequence, Tuple, Union

from . import bitmaps, facelets
from ._executor import (
    DEFAULT_EXECUTABLE,
    Executor,
    MotorFaultError,
    RobotProcessError,
    Timeouts,
)

__all__ = [
    "Direction",
    "Side",
    "move_token",
    "reset_faces",
    "rotate",
    "rotate_many",
    "solve",
    "start",
    "stop",
    "submit_face",
]


class Side(str, Enum):
    """The six sides, named by Singmaster face letter. Also used to name colors: a color is
    named by the side whose center has that color (centers never move)."""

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
ColorLike = Union[Side, str, int]


def _side(side: SideLike) -> Side:
    try:
        return Side(side.upper() if isinstance(side, str) else side)
    except ValueError:
        raise ValueError(f"unknown side {side!r}; expected one of U D L R F B") from None


def move_token(side: SideLike, direction: DirectionLike = Direction.CW) -> str:
    """Protocol move for a side and direction, e.g. ("R", "ccw") -> "R'".

    Raises ValueError for an unknown side or direction.
    """
    s = _side(side)
    try:
        d = Direction(direction.lower() if isinstance(direction, str) else direction)
    except ValueError:
        raise ValueError(f"unknown direction {direction!r}; expected cw, ccw or half") from None
    return s.value + _SUFFIX[d]


class _ScanState:
    """The cube's stickers as currently known, in the robot's fixed frame.

    54 entries in Kociemba order (U R F D L B, see cube_robot.facelets), each a face letter or
    None if not seen yet. Turns are applied as they happen, so stickers seen earlier follow the
    cube around.
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.stickers: List[Optional[str]] = [None] * 54
        for k, face in enumerate(facelets.FACES):
            self.stickers[9 * k + 4] = face  # centers are fixed

    def set_solved(self) -> None:
        self.stickers = list(facelets.SOLVED)

    def see(self, side: Side, colors: Sequence[str]) -> None:
        for square, color in enumerate(colors, start=1):
            self.stickers[bitmaps._kociemba_square(side.value, square)] = color

    def turned(self, moves: Iterable[str]) -> None:
        for face, quarters in facelets.parse_moves(list(moves)):
            perm = facelets.move_permutation(face, quarters)
            new: List[Optional[str]] = [None] * 54
            for i, sticker in enumerate(self.stickers):
                new[perm[i]] = sticker
            self.stickers = new

    def missing(self) -> List[str]:
        """Sides that still have stickers nobody has seen, in U F D B L R order."""
        return [f for f in bitmaps.FACE_ORDER
                if any(self.stickers[bitmaps._kociemba_square(f, s)] is None for s in range(1, 10))]

    def state(self) -> str:
        if self.missing():
            raise ValueError(f"faces not fully known yet: {' '.join(self.missing())}")
        return "".join(self.stickers)  # type: ignore[arg-type]


_executor: Optional[Executor] = None
_scan = _ScanState()


def _running() -> Executor:
    if _executor is None:
        raise RobotProcessError("robot not started; call start() first")
    return _executor


def start(
    path: Union[str, os.PathLike] = DEFAULT_EXECUTABLE,
    *,
    dry_run: bool = False,
    args: Sequence[str] = (),
    timeouts: Optional[Timeouts] = None,
) -> None:
    """Launch the executor and block until it is ready. Forgets any submitted faces."""
    global _executor
    if _executor is not None:
        raise RuntimeError("robot already started; call stop() first")
    _scan.reset()
    _executor = Executor(path, args=[*(["--dry-run"] if dry_run else []), *args],
                         timeouts=timeouts)


def stop() -> None:
    """Park the motors and shut the executor down. Safe to call when not started."""
    global _executor
    if _executor is not None:
        ex, _executor = _executor, None
        ex.close()


def _send_moves(moves: List[str]) -> None:
    try:
        _running().move(moves)
    except MotorFaultError:
        _scan.reset()  # the cube may be half-turned: everything seen so far is void
        raise
    _scan.turned(moves)


def rotate(side: SideLike, direction: DirectionLike = Direction.CW) -> None:
    """Turn one side and wait until the motors have stopped."""
    _send_moves([move_token(side, direction)])


def rotate_many(turns: Iterable[Tuple[SideLike, DirectionLike]]) -> List[str]:
    """Turn several sides in order, sent as one command. Returns the moves that were sent.

    All turns are checked before any motor moves.
    """
    moves = [move_token(s, d) for s, d in turns]
    if moves:
        _send_moves(moves)
    return moves


def _color(c: ColorLike) -> str:
    if isinstance(c, int) and not isinstance(c, bool):
        if not 1 <= c <= 6:
            raise ValueError(f"color number {c} out of range 1..6")
        return bitmaps.FACE_ORDER[c - 1]  # color k = center of face k, faces U F D B L R
    return _side(c).value


def submit_face(side: SideLike, colors: Sequence[ColorLike]) -> None:
    """Record the 9 colors the camera sees on `side` right now.

    `colors` is in reading order, left to right and top to bottom, with the faces laid out in
    this net (B hangs below D, so it is upside down compared with the others):

             U            1 2 3
          L  F  R         4 5 6
             D            7 8 9
             B

    Each color is a side letter / Side (the side whose center has that color) or a number 1..6
    for the centers of U F D B L R. Submitting a side again replaces what was seen before.
    Raises ValueError if the input is malformed or the center doesn't match the side.
    """
    s = _side(side)
    if len(colors) != 9:
        raise ValueError(f"face {s.value} needs 9 colors, got {len(colors)}")
    letters = [_color(c) for c in colors]
    if letters[4] != s.value:
        raise ValueError(f"center of face {s.value} reads {letters[4]}; centers never move, so "
                         "the face was probably misread or submitted for the wrong side")
    _scan.see(s, letters)


def reset_faces() -> None:
    """Forget every submitted face, e.g. to restart scanning."""
    _scan.reset()


def solve() -> List[str]:
    """Solve the cube from the submitted faces and run the solution.

    Returns the moves that were run (empty if the cube was already solved). Raises ValueError
    if some face hasn't been fully seen; RobotError (code BAD_STATE / UNSOLVABLE) if the faces
    don't make a valid cube, which usually means a misread color.
    """
    data = bitmaps.encode(_scan.state())
    try:
        moves = _running().solve(data)
    except MotorFaultError:
        _scan.reset()
        raise
    _scan.set_solved()
    return moves
