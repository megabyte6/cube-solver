"""Sticker-level cube model, built from 3D geometry.

Deliberately independent of the C++ solver: instead of the solver's hand-written cubie tables,
every sticker is a 3D position plus a surface normal, and a face turn rotates the stickers of one
layer by 90 degrees. This makes it a trustworthy cross-check of the solver's output, and it is
also what the scanning code needs to map stickers seen after scan moves back to the start frame.

State strings are 54 letters, faces in order U F D B L R, each face read row by row on the net
drawn by to_net() (B hangs below D, so it is upside down). This is the same layout as the
bitmap format in cube_robot.bitmaps.
"""

from __future__ import annotations

from typing import Dict, Iterable, List, Sequence, Tuple, Union

__all__ = ["SOLVED", "FACES", "apply_moves", "is_solved", "move_permutation", "parse_moves", "to_net"]

FACES = "UFDBLR"
SOLVED = "".join(f * 9 for f in FACES)

Vec = Tuple[int, int, int]

# Axes: x points to R, y points to U, z points to F.
_NORMALS: Dict[str, Vec] = {
    "U": (0, 1, 0), "D": (0, -1, 0),
    "R": (1, 0, 0), "L": (-1, 0, 0),
    "F": (0, 0, 1), "B": (0, 0, -1),
}


def _sticker_position(face: str, r: int, c: int) -> Vec:
    """Cubie position of the sticker at row r, column c (0..2) of `face` in the net."""
    if face == "U":  # seen from above, B at the top of the net
        return (c - 1, 1, r - 1)
    if face == "D":  # seen from below, F at the top of the net
        return (c - 1, -1, 1 - r)
    if face == "F":
        return (c - 1, 1 - r, 1)
    if face == "B":  # hangs below D, upside down: top row is next to D, left column next to L
        return (c - 1, r - 1, -1)
    if face == "R":  # seen from the right: left column is next to F
        return (1, 1 - r, 1 - c)
    if face == "L":  # seen from the left: left column is next to B
        return (-1, 1 - r, c - 1)
    raise ValueError(face)


_STICKERS: List[Tuple[Vec, Vec]] = [
    (_sticker_position(f, i // 3, i % 3), _NORMALS[f]) for f in FACES for i in range(9)
]
_INDEX = {s: i for i, s in enumerate(_STICKERS)}


def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a: Vec, b: Vec) -> int:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _rotate_cw(v: Vec, n: Vec) -> Vec:
    """Rotate v by 90 degrees clockwise as seen looking at the face with outward normal n."""
    # Rodrigues' formula with angle -90 degrees: v' = -(n x v) + n (n . v)
    c = _cross(n, v)
    d = _dot(n, v)
    return (-c[0] + n[0] * d, -c[1] + n[1] * d, -c[2] + n[2] * d)


def _quarter_turn(face: str) -> List[int]:
    """perm[i] = facelet that the sticker at facelet i moves to under one clockwise turn."""
    n = _NORMALS[face]
    perm = list(range(54))
    for i, (pos, normal) in enumerate(_STICKERS):
        if _dot(pos, n) == 1:  # sticker belongs to the turning layer
            perm[i] = _INDEX[(_rotate_cw(pos, n), _rotate_cw(normal, n))]
    return perm


_QUARTER = {f: _quarter_turn(f) for f in FACES}


def parse_moves(moves: Union[str, Iterable[str]]) -> List[Tuple[str, int]]:
    """Parse "R U' F2" (also R1/R3 and a trailing "(Nf)") into (face, quarter turns 1..3)."""
    tokens = moves.split() if isinstance(moves, str) else list(moves)
    out = []
    for t in tokens:
        if t.startswith("("):
            break
        if not (1 <= len(t) <= 2) or t[0] not in FACES:
            raise ValueError(f"bad move {t!r}")
        suffix = t[1:]
        q = {"": 1, "1": 1, "2": 2, "3": 3, "'": 3}.get(suffix)
        if q is None:
            raise ValueError(f"bad move {t!r}")
        out.append((t[0], q))
    return out


def move_permutation(face: str, quarters: int) -> List[int]:
    perm = list(range(54))
    for _ in range(quarters % 4):
        perm = [_QUARTER[face][p] for p in perm]
    return perm


def apply_moves(state: str, moves: Union[str, Iterable[str]]) -> str:
    """State after performing `moves` on a cube in `state`."""
    if len(state) != 54:
        raise ValueError("state must have 54 facelets")
    s = list(state)
    for face, q in parse_moves(moves):
        perm = move_permutation(face, q)
        new = [""] * 54
        for i, ch in enumerate(s):
            new[perm[i]] = ch
        s = new
    return "".join(s)


def is_solved(state: str) -> bool:
    """Every face shows a single color (the robot holds the cube in a fixed frame)."""
    return all(len(set(state[9 * k: 9 * k + 9])) == 1 for k in range(6))


def to_net(state: str) -> str:
    """Printable unfolded net: U on top, then L F R, then D, then B (upside down)."""
    def row(face: int, r: int) -> str:
        return " ".join(state[9 * face + 3 * r: 9 * face + 3 * r + 3])

    u, f, d, b, l, r_ = range(6)
    lines = []
    for r in range(3):
        lines.append(" " * 8 + row(u, r))
    for r in range(3):
        lines.append("  ".join(row(x, r) for x in (l, f, r_)))
    for r in range(3):
        lines.append(" " * 8 + row(d, r))
    for r in range(3):
        lines.append(" " * 8 + row(b, r))
    return "\n".join(lines)


def _sanity() -> Sequence[str]:  # pragma: no cover - quick self-check when run directly
    return [apply_moves(SOLVED, m) for m in ("R", "U", "F")]


if __name__ == "__main__":  # pragma: no cover
    for m, s in zip("RUF", _sanity()):
        print(m, s)
