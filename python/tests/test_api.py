"""Tests for the side-rotation function API, against the fake executor."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot import RobotError, RobotProcessError, Timeouts, api  # noqa: E402
from cube_robot.api import Direction, Side  # noqa: E402

FAKE = str(Path(__file__).with_name("fake_executor.py"))
FAST = Timeouts(startup=5, ping=1, move=1, move_per_move=0.1, solve=2, quit=2)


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


class ApiTests(unittest.TestCase):
    def tearDown(self):
        api.stop()

    def test_not_started(self):
        with self.assertRaises(RobotProcessError):
            api.rotate("U")

    def test_session(self):
        r = api.start(sys.executable, args=["-u", FAKE], timeouts=FAST)
        api.rotate(Side.U)
        api.rotate("R", Direction.CCW)
        self.assertEqual(api.rotate_many([("L", "cw"), (Side.D, "half")]), ["L", "D2"])
        self.assertEqual(api.rotate_many([]), [])
        with self.assertRaises(RuntimeError):
            api.start(sys.executable, args=["-u", FAKE], timeouts=FAST)
        api.stop()
        self.assertEqual(r.returncode, 0)
        api.stop()  # idempotent

    def test_executor_error(self):
        api.start(sys.executable, args=["-u", FAKE, "--reply-on", "MOVE=ERR BAD_MOVE nope"],
                  timeouts=FAST)
        with self.assertRaises(RobotError) as cm:
            api.rotate("U")
        self.assertEqual(cm.exception.code, "BAD_MOVE")


if __name__ == "__main__":
    unittest.main()
