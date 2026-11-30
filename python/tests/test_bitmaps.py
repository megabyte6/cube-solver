"""Tests for the color-bitmap state format."""

import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot.bitmaps import decode, encode, from_faces, to_faces  # noqa: E402
from cube_robot.facelets import FACES, SOLVED, apply_moves  # noqa: E402

# Worked out by hand from the net in cube_robot/bitmaps.py (same vectors as the C++ tests).
# Bytes per color (U F D B L R), faces U F D B L R.
HEX_SOLVED = "ff0000000000" "00ff00000000" "0000ff000000" "000000ff0000" "00000000ff00" "0000000000ff"
# After U: B is upside down, so its Kociemba top row is its bitmap bottom row (0x07).
HEX_AFTER_U = "ff0000000000" "001f0000e000" "0000ff000000" "000000f800e0" "000000071f00" "00e00000001f"
# After R: on B the column next to R is the bitmap's right column (squares 3,6,9 = 0x29).
HEX_AFTER_R = "d60000290000" "29d600000000" "0029d6000000" "000029d60000" "00000000ff00" "0000000000ff"


class BitmapTests(unittest.TestCase):
    def test_hand_worked_examples(self):
        self.assertEqual(decode(bytes.fromhex(HEX_SOLVED)), SOLVED)
        self.assertEqual(decode(bytes.fromhex(HEX_AFTER_U)), apply_moves(SOLVED, "U"))
        self.assertEqual(decode(bytes.fromhex(HEX_AFTER_R)), apply_moves(SOLVED, "R"))
        self.assertEqual(encode(apply_moves(SOLVED, "R")).hex(), HEX_AFTER_R)

    def test_from_faces(self):
        solved_faces = [[k + 1] * 9 for k in range(6)]
        self.assertEqual(from_faces(solved_faces).hex(), HEX_SOLVED)
        self.assertEqual(to_faces(bytes.fromhex(HEX_SOLVED)), solved_faces)
        bad_center = [face[:] for face in solved_faces]
        bad_center[0][4] = 2
        with self.assertRaises(ValueError):
            from_faces(bad_center)

    def test_round_trip(self):
        rng = random.Random(3)
        for _ in range(200):
            moves = " ".join(rng.choice(FACES) + rng.choice(["", "'", "2"]) for _ in range(25))
            state = apply_moves(SOLVED, moves)
            data = encode(state)
            self.assertEqual(len(data), 36)
            self.assertEqual(decode(data), state)

    def test_rejects_missing_or_double_color(self):
        data = bytearray.fromhex(HEX_SOLVED)
        data[0] &= 0x7F
        with self.assertRaises(ValueError):
            decode(bytes(data))
        data[0] |= 0x80
        data[6] |= 0x80
        with self.assertRaises(ValueError):
            decode(bytes(data))


if __name__ == "__main__":
    unittest.main()
