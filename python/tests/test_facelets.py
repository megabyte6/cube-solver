"""Tests for the independent geometry cube model, and a cross-check against the C++ solver's."""

import os
import random
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot.facelets import FACES, SOLVED, apply_moves, is_solved  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
CLI = os.environ.get("TWOPHASE_CLI", str(REPO / "build" / "solver" / "twophase"))


def random_moves(n, rng):
    return " ".join(rng.choice(FACES) + rng.choice(["", "'", "2"]) for _ in range(n))


class FaceletModelTests(unittest.TestCase):
    def test_group_properties(self):
        for f in FACES:
            self.assertEqual(apply_moves(SOLVED, [f] * 4), SOLVED)
            self.assertEqual(apply_moves(SOLVED, f"{f} {f}'"), SOLVED)
            self.assertEqual(apply_moves(SOLVED, f"{f}2"), apply_moves(SOLVED, f"{f} {f}"))
            self.assertNotEqual(apply_moves(SOLVED, f), SOLVED)
        # Sexy move has order 6.
        self.assertEqual(apply_moves(SOLVED, "R U R' U' " * 6), SOLVED)

    def test_inverse_sequence_restores(self):
        rng = random.Random(1)
        for _ in range(200):
            seq = random_moves(30, rng).split()
            inv = [m[0] + {"": "'", "'": "", "2": "2"}[m[1:]] for m in reversed(seq)]
            state = apply_moves(SOLVED, seq)
            self.assertEqual(sorted(state), sorted(SOLVED))  # 9 of each color
            self.assertEqual(apply_moves(state, inv), SOLVED)

    def test_is_solved(self):
        self.assertTrue(is_solved(SOLVED))
        self.assertFalse(is_solved(apply_moves(SOLVED, "R")))


@unittest.skipUnless(os.access(CLI, os.X_OK), f"twophase CLI not built: {CLI}")
class CrossCheckWithSolverTests(unittest.TestCase):
    def test_same_states_as_cpp_model(self):
        rng = random.Random(7)
        for _ in range(100):
            seq = random_moves(rng.randint(1, 30), rng)
            cpp = subprocess.run([CLI, "--scramble", seq], capture_output=True, text=True, check=True)
            self.assertEqual(cpp.stdout.strip(), apply_moves(SOLVED, seq), seq)


if __name__ == "__main__":
    unittest.main()
