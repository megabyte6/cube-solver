"""Cube state as color bitmaps: the format sent to the executor with SOLVE.

36 bytes = 6 colors x 6 faces, sent as 72 hex digits. Color 1's six bytes come first, then
color 2's, and so on. Within a color the bytes are for faces 1..6 = U F D B L R. Color k is the
color of face k's center.

Each byte is a bitmap of the face's 8 non-center squares: bit 7 (MSB) is square 1, then
squares 2, 3, 4, 6, 7, 8, and bit 0 is square 9. Squares are numbered 1..9 left to right, top to
bottom, as each face appears in this net:

         U
      L  F  R
         D
         B        <- B hangs below D, so it is upside down

The centers are fixed, so they are not sent.

    data = from_faces(faces)   # from the camera: 6 faces (U F D B L R) x 9 color numbers 1..6
    robot.solve(data)          # Robot sends it as hex
"""

from __future__ import annotations

from typing import List, Sequence

__all__ = ["FACE_ORDER", "NUM_BYTES", "from_faces", "to_faces", "encode", "decode"]

FACE_ORDER = "UFDBLR"  # face k+1 / color k+1 of the bitmap format
NUM_BYTES = 36
_SQUARES = (1, 2, 3, 4, 6, 7, 8, 9)  # MSB first
_KOCIEMBA_ORDER = "URFDLB"


def from_faces(faces: Sequence[Sequence[int]]) -> bytes:
    """Bitmaps from 6 faces (order U F D B L R), each 9 color numbers 1..6 in reading order.

    Face k's center (square 5) must be color k.
    """
    if len(faces) != 6:
        raise ValueError("expected 6 faces")
    out = bytearray(NUM_BYTES)
    for f, face in enumerate(faces):
        if len(face) != 9:
            raise ValueError(f"face {FACE_ORDER[f]} must have 9 squares")
        if face[4] != f + 1:
            raise ValueError(f"center of face {FACE_ORDER[f]} must be color {f + 1}, got {face[4]}")
        for j, square in enumerate(_SQUARES):
            color = face[square - 1]
            if not 1 <= color <= 6:
                raise ValueError(f"bad color {color!r} on face {FACE_ORDER[f]}")
            out[6 * (color - 1) + f] |= 0x80 >> j
    return bytes(out)


def to_faces(data: bytes) -> List[List[int]]:
    """Inverse of from_faces. Raises ValueError if a square has no color or several colors."""
    if len(data) != NUM_BYTES:
        raise ValueError(f"expected {NUM_BYTES} bytes")
    faces = []
    for f in range(6):
        face = [0] * 9
        face[4] = f + 1
        for j, square in enumerate(_SQUARES):
            colors = [c + 1 for c in range(6) if data[6 * c + f] & (0x80 >> j)]
            if len(colors) != 1:
                raise ValueError(f"square {square} of face {FACE_ORDER[f]} has colors {colors}")
            face[square - 1] = colors[0]
        faces.append(face)
    return faces


def _kociemba_square(face: str, square: int) -> int:
    pos = square - 1
    if face == "B":  # upside down in the bitmap net
        pos = 8 - pos
    return 9 * _KOCIEMBA_ORDER.index(face) + pos


def encode(state: str) -> bytes:
    """Bitmaps for a 54-letter Kociemba state string (as used by cube_robot.facelets)."""
    if len(state) != 54:
        raise ValueError("state must have 54 facelets")
    faces = [
        [FACE_ORDER.index(state[_kociemba_square(face, s)]) + 1 for s in range(1, 10)]
        for face in FACE_ORDER
    ]
    return from_faces(faces)


def decode(data: bytes) -> str:
    """54-letter Kociemba state string for the given bitmaps."""
    state = ["?"] * 54
    for face, squares in zip(FACE_ORDER, to_faces(data)):
        for s, color in enumerate(squares, start=1):
            state[_kociemba_square(face, s)] = FACE_ORDER[color - 1]
    return "".join(state)
