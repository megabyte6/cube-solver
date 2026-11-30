"""End-to-end: Executor against the real C++ executor in --dry-run mode.

Needs a built executable ($CUBE_SOLVER_BIN, default build/app/cube_solver). Solver tables are
taken from $TWOPHASE_TABLE_DIR (default: next to the executable) and generated if missing.
"""

import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot.bitmaps import encode  # noqa: E402
from cube_robot import api  # noqa: E402
from cube_robot.bitmaps import _kociemba_square  # noqa: E402
from cube_robot.facelets import apply_moves, is_solved  # noqa: E402

from cube_robot._executor import (  # noqa: E402
    DEFAULT_EXECUTABLE,
    MotorFaultError,
    Executor,
    RobotError,
    RobotProcessError,
    Timeouts,
)

EXE = DEFAULT_EXECUTABLE
SOLVED = "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"
# Reference-README cube (not reachable by a short scramble, so a real 19-move solve).
SCRAMBLED = "DUUBULDBFRBFRRULLLBRDFFFBLURDBFDFDRFRULBLUFDURRBLBDUDL"
TIMEOUTS = Timeouts(startup=60, ping=2, move=10, solve=60, quit=5)


def args(*extra):
    a = ["--dry-run", *extra]
    if os.environ.get("TWOPHASE_TABLE_DIR"):
        a += ["--tables", os.environ["TWOPHASE_TABLE_DIR"]]
    return a


@unittest.skipUnless(os.access(EXE, os.X_OK), f"executor not built: {EXE}")
class EndToEndTests(unittest.TestCase):
    def test_full_session(self):
        with Executor(EXE, args(), TIMEOUTS) as r:
            r.ping()
            # A face-turn "scan plan" followed by solving the resulting state.
            r.move("U")
            r.move("U'")
            moves = r.solve(SCRAMBLED)
            self.assertTrue(1 <= len(moves) <= 20, moves)
            self.assertTrue(all(m[0] in "UDLRFB" for m in moves))
            self.assertEqual(r.solve(SOLVED), [])
        self.assertEqual(r.returncode, 0)

    def test_solve_with_bitmaps(self):
        with Executor(EXE, args(), TIMEOUTS) as r:
            moves = r.solve(encode(SCRAMBLED))
            self.assertTrue(is_solved(apply_moves(SCRAMBLED, moves)), moves)
            self.assertEqual(r.solve(encode(SOLVED)), [])

    def test_every_error_code(self):
        with Executor(EXE, args("--fault-after", "3"), TIMEOUTS) as r:
            cases = [
                ("BAD_COMMAND", lambda: r._cmd("DANCE", 2)),
                ("BAD_ARGS", lambda: r._cmd("PING extra", 2)),
                ("BAD_ARGS", lambda: r._cmd("MOVE", 2)),
                ("BAD_MOVE", lambda: r.move("x")),
                ("BAD_MOVE", lambda: r.move("R", "Q")),
                ("BAD_STATE", lambda: r.solve("UUU")),
                ("BAD_STATE", lambda: r.solve(SOLVED[:-1] + "X")),
                ("BAD_STATE", lambda: r.solve(bytes(36))),  # no square has a color
                ("UNSOLVABLE", lambda: r.solve(SOLVED[:7] + "F" + SOLVED[8:19] + "U" + SOLVED[20:])),
            ]
            for code, call in cases:
                with self.subTest(code=code):
                    with self.assertRaises(RobotError) as cm:
                        call()
                    self.assertEqual(cm.exception.code, code)
            r.move("R", "L")  # turns 1 and 2
            with self.assertRaises(MotorFaultError):
                r.move("F")  # turn 3: simulated fault

    def test_stdout_has_only_protocol_lines(self):
        p = subprocess.run(
            [EXE, *args()], input="PING\nMOVE R2 U'\nBOGUS\nSOLVE " + SCRAMBLED + "\nQUIT\n",
            capture_output=True, text=True, timeout=60,
        )
        self.assertEqual(p.returncode, 0, p.stderr)
        lines = p.stdout.splitlines()
        self.assertEqual(lines[:3], ["READY", "OK", "OK"])
        self.assertTrue(lines[3].startswith("ERR BAD_COMMAND"))
        self.assertTrue(lines[4].startswith("OK "))
        self.assertEqual(lines[5:], ["OK"])

    def test_eof_parks_and_exits(self):
        p = subprocess.run([EXE, *args()], input="PING\n", capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 0)
        self.assertEqual(p.stdout.splitlines(), ["READY", "OK"])
        self.assertIn("parked", p.stderr)

    def test_controller_death_mid_move_stops_motors(self):
        # Long simulated moves; close both pipes mid-move as if Python had been killed.
        p = subprocess.Popen([EXE, *args("--move-delay", "2000")], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.assertEqual(p.stdout.readline().strip(), "READY")
        p.stdin.write("MOVE R R R R R\n")
        p.stdin.flush()
        time.sleep(0.5)
        t0 = time.monotonic()
        p.stdin.close()
        p.stdout.close()
        p.wait(timeout=10)
        self.assertLess(time.monotonic() - t0, 2)  # did not finish the 10 s of moves
        err = p.stderr.read()
        p.stderr.close()
        self.assertIn("aborted", err)
        self.assertIn("parked", err)

    def test_sigterm_parks(self):
        p = subprocess.Popen([EXE, *args("--move-delay", "2000")], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.assertEqual(p.stdout.readline().strip(), "READY")
        p.stdin.write("MOVE R R R\n")
        p.stdin.flush()
        time.sleep(0.3)
        p.send_signal(signal.SIGTERM)
        p.wait(timeout=5)
        err = p.stderr.read()
        for f in (p.stdin, p.stdout, p.stderr):
            f.close()
        self.assertIn("parked", err)

    def test_executor_killed_mid_move(self):
        r = Executor(EXE, args("--move-delay", "2000"), TIMEOUTS)
        import threading
        threading.Timer(0.3, r._proc.kill).start()
        with self.assertRaises(RobotProcessError) as cm:
            r.move("R", "R")
        self.assertEqual(cm.exception.returncode, -signal.SIGKILL)
        r.close()


@unittest.skipUnless(os.access(EXE, os.X_OK), f"executor not built: {EXE}")
class ApiEndToEndTests(unittest.TestCase):
    def test_scan_with_turns_then_solve(self):
        # Scan SCRAMBLED with turns in between (all six sides, then three turns, then R again), and
        # check the solution the executor ran really solves the cube as it ended up.
        def seen(state, side):
            return [state[_kociemba_square(side, s)] for s in range(1, 10)]

        api.start(EXE, args=args(), timeouts=TIMEOUTS)
        try:
            cube = SCRAMBLED
            for side in "UFDBLR":
                api.submit_face(side, seen(cube, side))
            api.rotate("U")
            api.rotate_many([("R", "ccw"), ("F", "half")])
            cube = apply_moves(cube, "U R' F2")
            api.submit_face("R", seen(cube, "R"))  # re-seeing a side is fine
            moves = api.solve()
            self.assertTrue(is_solved(apply_moves(cube, moves)), moves)
        finally:
            api.stop()


if __name__ == "__main__":
    unittest.main()
