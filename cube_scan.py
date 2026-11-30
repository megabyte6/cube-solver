"""
cube_scan.py -- camera scanning for the Rubik's cube solver.

Scans all 48 non-centre stickers by turning faces 2, 6, 4, 5 (front, right,
back, left) through their four positions, sampling the two fixed corner
cameras after each quarter turn.  Each face is turned 4 times; the 4th turn
returns it to its starting position, so the cube ends where it began.

The motor hook needs your hardware -- fill it in (marked TODO) and set DEMO=False:

    turn(face, clockwise)     -> rotate one face with the robot

Outputs: a dict faces[face_number] = colour (your solved colour scheme), and
scan() returns {(face, row, col): colour} for all 48 stickers.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from tools.classifier import Classifier

# Face numbers: 1=top, 2=front, 3=bottom, 4=back, 5=left, 6=right.
# Cube geometry maps each face turn to a sticker-slot permutation.
# Face letters map to normal, up, and right vectors.
_VECTORS = {
    "U": ((0, 1, 0), (0, 0, -1), (1, 0, 0)),   # 1 top
    "F": ((0, 0, 1), (0, 1, 0), (1, 0, 0)),    # 2 front
    "D": ((0, -1, 0), (0, 0, 1), (1, 0, 0)),   # 3 bottom
    "B": ((0, 0, -1), (0, 1, 0), (-1, 0, 0)),  # 4 back
    "L": ((-1, 0, 0), (0, 1, 0), (0, 0, 1)),   # 5 left
    "R": ((1, 0, 0), (0, 1, 0), (0, 0, -1)),   # 6 right
}

NUM_TO_LETTER = {1: "U", 2: "F", 3: "D", 4: "B", 5: "L", 6: "R"}
LETTER_TO_NUM = {v: k for k, v in NUM_TO_LETTER.items()}


def _slot_pos(face: str, i: int, j: int):
    """Unique 3-D position (scaled x3) of the (i, j) facelet, i,j in 0..2."""
    n, u, r = _VECTORS[face]
    return (3 * n[0] + (2 - 2 * i) * u[0] + (2 * j - 2) * r[0],
            3 * n[1] + (2 - 2 * i) * u[1] + (2 * j - 2) * r[1],
            3 * n[2] + (2 - 2 * i) * u[2] + (2 * j - 2) * r[2])


SLOT = {_slot_pos(f, i, j): (f, i, j)
        for f in _VECTORS for i in range(3) for j in range(3)}


def _rotate_front(p, clockwise: bool):
    if clockwise:
        return (p[1], -p[0], p[2])
    return (-p[1], p[0], p[2])


def _rotate_back(p, clockwise: bool):
    if clockwise:
        return (-p[1], p[0], p[2])
    return (p[1], -p[0], p[2])


def _rotate_right(p, clockwise: bool):
    if clockwise:
        return (p[0], p[2], -p[1])
    return (p[0], -p[2], p[1])


def _rotate_left(p, clockwise: bool):
    if clockwise:
        return (p[0], -p[2], p[1])
    return (p[0], p[2], -p[1])


def _make_move(face: str, clockwise: bool):
    """Return a slot -> new-slot mapping for a quarter turn of `face`."""
    if face == "F":
        rotate = _rotate_front
        axis = 2
        direction = 1
    elif face == "B":
        rotate = _rotate_back
        axis = 2
        direction = -1
    elif face == "R":
        rotate = _rotate_right
        axis = 0
        direction = 1
    elif face == "L":
        rotate = _rotate_left
        axis = 0
        direction = -1
    else:
        raise ValueError(f"Unknown face: {face}")

    move = {}
    for position in SLOT:
        if position[axis] * direction >= 2:
            rotated_position = rotate(position, clockwise)
            move[SLOT[position]] = SLOT[rotated_position]
    return move


MOVES = {f"{f}{'+' if cw else '-'}": _make_move(f, cw)
         for f in "FBLR" for cw in (True, False)}


def _apply(state, move):
    """Apply a move (slot -> slot) to state (slot -> original sticker)."""
    new = dict(state)
    for src, dst in move.items():
        new[dst] = state[src]
    return new


# Camera sample slots in image order, top to bottom within each column.
VISIBLE = [
    ("F", 0, 2), ("F", 1, 2), ("F", 2, 2),
    ("R", 0, 0), ("R", 1, 0), ("R", 2, 0),
    ("B", 0, 2), ("B", 1, 2), ("B", 2, 2),
    ("L", 0, 0), ("L", 1, 0), ("L", 2, 0),
]

# Hardware hooks.

def turn(face: int, clockwise: bool) -> None:
    """Turn face `face` (1..6) one quarter turn.

    `clockwise` is relative to looking at the face from outside the cube.
    """
    raise NotImplementedError("TODO: drive the robot's motor for this face")


CAMERA_NAMES = {1: "pi2.1", 2: "h7"}
CLASSIFIER_CAMERAS = {1: "pi", 2: "h7"}


def nearest(camera: int, r: float, g: float, classifiers: dict[int, Classifier]):
    """Return the closest colour name using that camera's trained classifier."""
    colour, _ = classifiers[camera].nearest(r, g)
    return colour


def sample_rg(camera: int, x: int, y: int, images: dict, index: int):
    """Sample normalized red and green chroma at a pixel in a captured frame."""
    from tools.sample_point import sample_box

    camera_name = CAMERA_NAMES[camera]
    if camera_name not in images:
        raise RuntimeError(f"No frame available from camera {camera_name}")

    sample = sample_box(images[camera_name], x, y, index)
    r, g = sample["r"], sample["g"]
    if not math.isfinite(r) or not math.isfinite(g):
        raise ValueError(f"Camera {camera_name} returned an invalid sample at ({x}, {y})")
    return r, g


# Calibration positions: six per camera, ordered to match VISIBLE.

POSITION_FILES = {1: "pi_points.txt", 2: "h7_points.txt"}


def load_positions(path: str | Path) -> list[tuple[int, int]]:
    """Load exactly six (x, y) scan points from a text file."""
    from tools.sample_point import parse_points

    positions_path = Path(path)
    if not positions_path.is_absolute():
        positions_path = Path(__file__).resolve().parent / positions_path

    points = parse_points(positions_path)
    if len(points) != 6:
        raise ValueError(
            f"{positions_path} must contain exactly 6 scan points; found {len(points)}"
        )
    return points

# Center colors mapped to face numbers.
faces = {
    1: "white", 
    2: "green", 
    3: "yellow", 
    4: "blue", 
    5: "red", 
    6: "orange",
}

# Bitmap order for one face, excluding its center.
BITMAP_ORDER = [(1, 1), (1, 2), (1, 3), (2, 1), (2, 3), (3, 1), (3, 2), (3, 3)]


def scan():
    """Run the full scan.

    Returns {(face, row, col): colour} for all 48 stickers (row, col in 1..3;
    the centre (2, 2) is not included).
    """
    colour_at = {}
    state = {slot: slot for slot in SLOT.values()}
    if DEMO:
        camera_controller = None
        classifiers = {}
        sample_points = [(camera, 0, 0) for camera in (1,) * 6 + (2,) * 6]
    else:
        from camera_controller import CameraController
        from tools.classifier import Classifier

        sample_points = [
            (camera, x, y)
            for camera in (1, 2)
            for x, y in load_positions(POSITION_FILES[camera])
        ]
        classifiers = {
            camera: Classifier(camera=name)
            for camera, name in CLASSIFIER_CAMERAS.items()
        }
        camera_controller = CameraController()

    def photograph():
        images = camera_controller.capture_all() if camera_controller else {}
        for index, (slot, (cam, x, y)) in enumerate(zip(VISIBLE, sample_points)):
            if DEMO:
                colour = "?"
            else:
                r, g = sample_rg(cam, x, y, images, index)
                colour = nearest(cam, r, g, classifiers)
            face_letter, i, j = state[slot]           # original sticker here
            colour_at[(LETTER_TO_NUM[face_letter], i + 1, j + 1)] = colour

    photograph()                                      # starting position

    for face_num in (2, 6, 4, 5):                     # front, right, back, left
        move = MOVES[NUM_TO_LETTER[face_num] + "+"]
        for _ in range(3):
            turn(face_num, True)
            state = _apply(state, move)
            photograph()
        turn(face_num, True)                          # 4th turn: back to start
        state = _apply(state, move)

    return colour_at


def print_map(colour_at):
    """Print the six faces in bitmap (reading) order."""
    for face_num in range(1, 7):
        row = "".join(str(colour_at.get((face_num, r, c), "?"))
                      for r, c in BITMAP_ORDER)
        print(f"{face_num}: {row}")


def to_bitmaps(colour_at):
    """Return one 48-bit string per face color, ordered face 1 through 6."""
    face_numbers = set(range(1, 7))
    if set(faces) != face_numbers:
        raise ValueError("Fill faces with a color for each face number 1 through 6")

    face_colours = [faces[face_num] for face_num in range(1, 7)]
    if any(not isinstance(colour, str) or not colour.strip()
           for colour in face_colours):
        raise ValueError("Each face must have a non-empty color name")
    if len(set(face_colours)) != 6:
        raise ValueError("Each face must have a unique center color")

    sticker_order = [
        (face_num, row, col)
        for face_num in range(1, 7)
        for row, col in BITMAP_ORDER
    ]
    missing = [slot for slot in sticker_order if slot not in colour_at]
    if missing:
        raise ValueError(f"Scan is missing {len(missing)} of the 48 sticker positions")

    unknown_colours = {
        colour_at[slot] for slot in sticker_order
        if colour_at[slot] not in face_colours
    }
    if unknown_colours:
        raise ValueError(
            f"Scan contains colors not listed in faces: {sorted(unknown_colours)}"
        )

    return {
        face_num: "".join(
            "1" if colour_at[slot] == faces[face_num] else "0"
            for slot in sticker_order
        )
        for face_num in range(1, 7)
    }


# Demo and entry point.

DEMO = True

if DEMO:
    def turn(face: int, clockwise: bool) -> None:
        print(f"    turn face {face} {'clockwise' if clockwise else 'ccw'}")


if __name__ == "__main__":
    colour_at = scan()
    print_map(colour_at)
    if faces and not DEMO:
        for face_num, bitmap in to_bitmaps(colour_at).items():
            print(f"{face_num} ({faces[face_num]}): {bitmap}")
    n = len(colour_at)
    if n == 48:
        print(f"[ok] mapping complete: {n}/48 stickers captured")
    else:
        print(f"[warn] only {n}/48 stickers captured -- check VISIBLE/SAMPLE_POINTS")
