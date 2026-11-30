"""Tests for the public API (cube_robot.api), against the fake executor."""

import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot import MotorFaultError, RobotError, RobotProcessError, Timeouts, api  # noqa: E402
from cube_robot import bitmaps  # noqa: E402
from cube_robot.api import Direction, Side, _ScanState  # noqa: E402
from cube_robot.facelets import FACES, SOLVED, apply_moves  # noqa: E402

FAKE = str(Path(__file__).with_name("fake_executor.py"))
FAST = Timeouts(startup=5, ping=1, move=1, move_per_move=0.1, solve=2, quit=2)


def start_fake(*args):
    api.start(sys.executable, args=["-u", FAKE, *args], timeouts=FAST)


def face_colors(state: str, side: str):
    """What the camera would report for `side` of a cube in `state` (side letters)."""
    return [state[bitmaps._kociemba_square(side, s)] for s in range(1, 10)]


def random_moves(rng, n):
    return [rng.choice(FACES) + rng.choice(["", "'", "2"]) for _ in range(n)]


class MoveTokenTests(unittest.TestCase):
    def test_tokens(self):
        self.assertEqual(api.move_token(Side.U), "U")
        self.assertEqual(api.move_token("r", Direction.CCW), "R'")
        self.assertEqual(api.move_token("F", "HALF"), "F2")
        self.assertEqual(api.move_token(Side.B, "ccw"), "B'")

    def test_invalid(self):
        for side, d in [("x", "cw"), ("UU", "cw"), ("U", "left"), ("U", "")]:
            with self.assertRaises(ValueError):
                api.move_token(side, d)


class ScanStateTests(unittest.TestCase):
    def test_faces_seen_between_turns(self):
        # Scan a random cube, seeing random sides with random turns in between. Every sticker
        # the tracker knows must match the true cube at all times, and once the missing sides
        # are seen the state must be exactly the true cube.
        rng = random.Random(1)
        for _ in range(200):
            cube = apply_moves(SOLVED, random_moves(rng, 20))
            scan = _ScanState()
            for _ in range(8):
                side = rng.choice("UFDBLR")
                scan.see(Side(side), face_colors(cube, side))
                moves = random_moves(rng, rng.randint(0, 3))
                scan.turned(moves)
                cube = apply_moves(cube, moves)
                for i, sticker in enumerate(scan.stickers):
                    self.assertIn(sticker, (None, cube[i]))
            for side in scan.missing():
                scan.see(Side(side), face_colors(cube, side))
            self.assertEqual(scan.state(), cube)

    def test_missing(self):
        scan = _ScanState()
        self.assertEqual(scan.missing(), list("UFDBLR"))
        scan.see(Side.U, list("UUUUUUUUU"))
        scan.turned(["R"])  # moves 3 U stickers onto B, 3 unknown ones onto U
        self.assertEqual(scan.missing(), list("UFDBLR"))
        with self.assertRaises(ValueError):
            scan.state()


class ApiTests(unittest.TestCase):
    def tearDown(self):
        api.stop()

    def test_not_started(self):
        with self.assertRaises(RobotProcessError):
            api.rotate("U")

    def test_rotate(self):
        start_fake()
        api.rotate(Side.U)
        api.rotate("R", Direction.CCW)
        self.assertEqual(api.rotate_many([("L", "cw"), (Side.D, "half")]), ["L", "D2"])
        self.assertEqual(api.rotate_many([]), [])
        with self.assertRaises(RuntimeError):
            start_fake()
        api.stop()
        api.stop()  # idempotent

    def test_scan_then_solve(self):
        # The cube starts one U' away from solved. Every face is seen in that position, then
        # the scan turns U. The fake only answers plain OK for the solved cube, so the seen
        # stickers must have been carried through the U turn.
        start_fake()
        cube = apply_moves(SOLVED, "U'")
        for side in "UFDBL":
            api.submit_face(side, face_colors(cube, side))
        with self.assertRaises(ValueError):
            api.solve()  # R not seen yet
        api.submit_face("R", face_colors(cube, "R"))
        api.rotate("U")
        self.assertEqual(api.solve(), [])

    def test_unsolved_cube(self):
        start_fake()
        cube = apply_moves(SOLVED, "R U")
        for k, side in enumerate("UFDBLR"):
            # mix color formats: numbers 1..6 for some faces, Side values for others
            colors = face_colors(cube, side)
            if k % 2:
                colors = [bitmaps.FACE_ORDER.index(c) + 1 for c in colors]
            else:
                colors = [Side(c) for c in colors]
            api.submit_face(side, colors)
        self.assertEqual(api.solve(), ["R", "U", "R'", "U'"])

    def test_submit_face_validation(self):
        for side, colors in [("U", "UUUU"), ("U", "UUUURUUUU"), ("Q", "QQQQQQQQQ"),
                             ("U", [1, 1, 1, 1, 1, 1, 1, 1, 7]), ("U", "UUUUUUUUX")]:
            with self.subTest(side=side, colors=colors):
                with self.assertRaises(ValueError):
                    api.submit_face(side, list(colors))

    def test_executor_error_keeps_faces(self):
        start_fake("--reply-on", "MOVE=ERR BAD_MOVE nope")
        api.submit_face("U", "UUUUUUUUU")
        with self.assertRaises(RobotError) as cm:
            api.rotate("U")
        self.assertEqual(cm.exception.code, "BAD_MOVE")
        for side in "FDBLR":
            api.submit_face(side, face_colors(SOLVED, side))
        self.assertEqual(api.solve(), [])  # the failed turn was not applied to the tracked state

    def test_motor_fault_forgets_faces(self):
        start_fake("--reply-on", "MOVE=ERR MOTOR_FAULT U motor stalled")
        for side in "UFDBLR":
            api.submit_face(side, face_colors(SOLVED, side))
        with self.assertRaises(MotorFaultError):
            api.rotate("U")
        with self.assertRaises(ValueError):
            api.solve()


if __name__ == "__main__":
    unittest.main()
