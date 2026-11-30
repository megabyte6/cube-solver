"""Executor client tests against the fake executor (no C++ needed)."""

import logging
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot._executor import (  # noqa: E402
    MotorFaultError,
    Executor,
    RobotError,
    RobotProcessError,
    RobotProtocolError,
    RobotTimeoutError,
    Timeouts,
)

FAKE = str(Path(__file__).with_name("fake_executor.py"))
SOLVED = "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"
FAST = Timeouts(startup=5, ping=1, move=1, move_per_move=0.1, solve=2, quit=2)


def fake(*args, timeouts=FAST):
    # Python runs the fake; Executor treats sys.executable as the "executable" path.
    return Executor(sys.executable, args=["-u", FAKE, *args], timeouts=timeouts)


class RobotTests(unittest.TestCase):
    def test_session(self):
        with fake() as r:
            r.ping()
            r.move("R", "U'")
            r.move(["F2", "B"])
            r.move("L D2")
            self.assertEqual(r.solve(SOLVED), [])
            self.assertEqual(r.solve("D" * 54), ["R", "U", "R'", "U'"])
        self.assertEqual(r.returncode, 0)

    def test_error_replies(self):
        with fake("--reply-on", "PING=ERR UNSOLVABLE weird") as r:
            with self.assertRaises(RobotError) as cm:
                r.move("x")
            self.assertEqual(cm.exception.code, "BAD_MOVE")
            with self.assertRaises(RobotError) as cm:
                r.solve("UUU")
            self.assertEqual(cm.exception.code, "BAD_STATE")
            with self.assertRaises(RobotError) as cm:
                r._cmd("DANCE", 1)
            self.assertEqual(cm.exception.code, "BAD_COMMAND")
            with self.assertRaises(RobotError) as cm:
                r._cmd("PING", 1)
            self.assertEqual((cm.exception.code, cm.exception.message), ("UNSOLVABLE", "weird"))
            r.move("R")  # still usable after errors

    def test_motor_fault_is_distinct(self):
        with fake("--reply-on", "MOVE=ERR MOTOR_FAULT U motor stalled") as r:
            with self.assertRaises(MotorFaultError) as cm:
                r.move("U")
            self.assertIsInstance(cm.exception, RobotError)
            self.assertEqual(cm.exception.message, "U motor stalled")

    def test_startup_timeout(self):
        t0 = time.monotonic()
        with self.assertRaises(RobotTimeoutError):
            fake("--no-ready", timeouts=Timeouts(startup=0.5))
        self.assertLess(time.monotonic() - t0, 3)

    def test_command_timeout_kills_child(self):
        r = fake("--hang-on", "MOVE")
        t0 = time.monotonic()
        with self.assertRaises(RobotTimeoutError):
            r.move("R")
        self.assertLess(time.monotonic() - t0, 3)
        self.assertIsNotNone(r.returncode)  # killed
        with self.assertRaises(RobotProcessError):
            r.ping()
        r.close()

    def test_child_dies_mid_command(self):
        r = fake("--die-on", "SOLVE")
        with self.assertRaises(RobotProcessError) as cm:
            r.solve(SOLVED)
        self.assertEqual(cm.exception.returncode, 3)
        self.assertIn("exit code 3", str(cm.exception))
        r.close()

    def test_child_fails_at_startup(self):
        with self.assertRaises(RobotProcessError):
            Executor(sys.executable, args=["-c", "import sys; sys.exit(5)"], timeouts=FAST)

    def test_missing_executable(self):
        with self.assertRaises(RobotProcessError):
            Executor("/nonexistent/cube_solver", timeouts=FAST)

    def test_garbage_reply(self):
        with fake("--garbage-on", "PING") as r:
            with self.assertRaises(RobotProtocolError):
                r.ping()

    def test_close_is_idempotent_and_forwards_stderr(self):
        with self.assertLogs("cube_robot._executor.executor", level=logging.INFO) as logs:
            r = fake()
            r.ping()
            r.close()
            r.close()
        self.assertTrue(any("fake executor starting" in m for m in logs.output))
        with self.assertRaises(RobotProcessError):
            r.ping()

    def test_rejects_bad_lines_locally(self):
        with fake() as r:
            with self.assertRaises(ValueError):
                r._cmd("PING\nPING", 1)
            with self.assertRaises(ValueError):
                r.move()


if __name__ == "__main__":
    unittest.main()
