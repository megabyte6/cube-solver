"""
cube_scan.py -- camera scanning for the Rubik's cube solver.

Scans all 48 non-centre stickers by turning faces 2, 6, 4, 5 (front, right,
back, left) through their four positions, sampling the two fixed corner
cameras after each quarter turn. Each face returns to its starting position.

scan_and_solve() connects the scan to cube_robot.api: it starts the executor,
turns the motors, submits the scanned faces, and runs the solution.
With DEMO=True, the cameras still scan and classify stickers, while each turn
waits for a manual rotation.

Outputs: a dict faces[face_number] = colour (your solved colour scheme), and
scan() returns {(face, row, col): colour} for all 48 stickers.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import TYPE_CHECKING

_PYTHON_ROOT = str(Path(__file__).resolve().parent / "python")
if _PYTHON_ROOT not in sys.path:
    sys.path.insert(0, _PYTHON_ROOT)

from cube_robot import api as robot_api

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
DEMO = True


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
    if DEMO:
        print(f"    turn face {face} {'clockwise' if clockwise else 'ccw'}")
        input("Turn the face manually, then press Enter to continue...")
        return
    robot_api.rotate(NUM_TO_LETTER[face], "cw" if clockwise else "ccw")


CAMERA_NAMES = {1: "pi2.1", 2: "h7"}
CLASSIFIER_CAMERAS = {1: "pi", 2: "h7"}


def nearest(camera: int, r: float, g: float, classifiers: dict[int, Classifier]):
    """Return the closest colour name using that camera's trained classifier."""
    colour, _ = classifiers[camera].nearest(r, g)
    return colour


def sample_rg(camera: int, x: int, y: int, images: dict, index: int):
    """Sample normalized red and green chroma at a pixel in a captured frame."""
    from tools.sample_point import CAMERA_BOX_SIZES, sample_box

    camera_name = CAMERA_NAMES[camera]
    if camera_name not in images:
        raise RuntimeError(f"No frame available from camera {camera_name}")

    sample = sample_box(
        images[camera_name], x, y, index, CAMERA_BOX_SIZES[CLASSIFIER_CAMERAS[camera]]
    )
    r, g = sample["r"], sample["g"]
    if not math.isfinite(r) or not math.isfinite(g):
        raise ValueError(f"Camera {camera_name} returned an invalid sample at ({x}, {y})")
    return r, g


def jpeg_roundtrip(images: dict) -> dict:
    """Encode captured frames like the training JPGs, then read them back."""
    import tempfile
    import cv2

    decoded_images = {}
    with tempfile.TemporaryDirectory(prefix="cube-scan-") as temp_dir:
        for camera_name, image in images.items():
            path = Path(temp_dir) / f"{camera_name}.jpg"
            if not cv2.imwrite(str(path), image):
                raise OSError(f"Could not save temporary scan image: {path}")

            decoded = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if decoded is None:
                raise OSError(f"Could not read temporary scan image: {path}")
            decoded_images[camera_name] = decoded

    return decoded_images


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
    1: "white",  #up
    2: "green", #front
    3: "yellow", #down
    4: "blue", #back
    5: "orange", #left
    6: "red", #right
}
#LDFDBRDBR
# Bitmap order for one face, excluding its center.
BITMAP_ORDER = [(1, 1), (1, 2), (1, 3), (2, 1), (2, 3), (3, 1), (3, 2), (3, 3)]


def scan():
    """Run the full scan.

    Returns {(face, row, col): colour} for all 48 stickers (row, col in 1..3;
    the centre (2, 2) is not included).
    """
    colour_at = {}
    state = {slot: slot for slot in SLOT.values()}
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
        images = jpeg_roundtrip(camera_controller.capture_all())
        for index, (slot, (cam, x, y)) in enumerate(zip(VISIBLE, sample_points)):
            face_letter, i, j = state[slot]           # original sticker here
            r, g = sample_rg(cam, x, y, images, index)
            colour = nearest(cam, r, g, classifiers)
            camera_name = CAMERA_NAMES[cam]
            print(
                f"[scan] {camera_name} ({x}, {y}) -> "
                f"{face_letter}({i + 1}, {j + 1}): {colour} "
                f"(r={r!r}, g={g!r})"
            )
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
    """Print each face's stickers, labeled with its configured center color."""
    for face_num in range(1, 7):
        row = "".join(str(colour_at.get((face_num, r, c), "?"))
                      for r, c in BITMAP_ORDER)
        print(f"{face_num} ({faces[face_num]}): {row}")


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


def submit_to_robot(colour_at) -> None:
    """Submit the scan's 48 stickers and known centers to the robot API."""
    _ = to_bitmaps(colour_at)
    colour_to_side = {
        colour: NUM_TO_LETTER[face_num]
        for face_num, colour in faces.items()
    }

    for face_num in range(1, 7):
        side = NUM_TO_LETTER[face_num]
        face_colours = []
        for row in range(1, 4):
            for col in range(1, 4):
                colour = (
                    faces[face_num]
                    if (row, col) == (2, 2)
                    else colour_at[(face_num, row, col)]
                )
                face_colours.append(colour_to_side[colour])
        if side == "B":
            face_colours.reverse()
        robot_api.submit_face(side, face_colours)


def scan_and_solve():
    """Scan with motor control, submit the result, and run the robot solution."""
    if DEMO:
        raise RuntimeError("scan_and_solve requires DEMO=False")

    robot_api.start(args=["--substitute", "R'=R' R' R"])
    try:
        colour_at = scan()
        submit_to_robot(colour_at)
        solution = robot_api.solve()
        return colour_at, solution
    finally:
        robot_api.stop()


# Demo and entry point.

if __name__ == "__main__":
    if DEMO:
        colour_at = scan()
        solution = []
    else:
        colour_at, solution = scan_and_solve()

    print_map(colour_at)
    if not DEMO:
        print(f"[solve] executed {len(solution)} move(s): {' '.join(solution)}")
    n = len(colour_at)
    if n == 48:
        print(f"[ok] mapping complete: {n}/48 stickers captured")
    else:
        print(f"[warn] only {n}/48 stickers captured -- check VISIBLE/SAMPLE_POINTS")
