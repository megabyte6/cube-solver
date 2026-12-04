#!/usr/bin/env python3
"""Demo: scramble a cube, solve it through the robot protocol, and independently verify.

The scramble and the verification use cube_robot.facelets (a 3D-geometry cube model that shares
no code or tables with the C++ solver). The solve goes through the real path the robot uses:
cube_robot.api (submit_face x 6, solve) -> cube_solver (in --dry-run mode, so no motors).

    python3 tools/demo.py                              # one random 25-move scramble
    python3 tools/demo.py --scramble "R U R' U' F2 D"  # your own scramble
    python3 tools/demo.py --state <54 letters>         # a real cube you typed in
    python3 tools/demo.py --count 100 --quiet          # many random cubes, summary only
"""

import argparse
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cube_robot import DEFAULT_EXECUTABLE, RobotError, Timeouts, api  # noqa: E402
from cube_robot.bitmaps import FACE_ORDER, encode, to_faces  # noqa: E402
from cube_robot.facelets import FACES, SOLVED, apply_moves, is_solved, to_net  # noqa: E402


def random_scramble(n: int, rng: random.Random) -> str:
    moves, last = [], None
    while len(moves) < n:
        face = rng.choice(FACES)
        if face == last:
            continue
        last = face
        moves.append(face + rng.choice(["", "'", "2"]))
    return " ".join(moves)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--scramble", help="scramble moves, e.g. \"R U R' U'\"")
    src.add_argument("--state", help="54-letter cube state (faces U F D B L R)")
    ap.add_argument("--count", type=int, default=1, help="number of random cubes (default 1)")
    ap.add_argument("--length", type=int, default=25, help="random scramble length (default 25)")
    ap.add_argument("--seed", type=int, help="random seed, for repeatable runs")
    ap.add_argument("--exe", default=DEFAULT_EXECUTABLE, help="cube_solver executable")
    ap.add_argument("--tables", help="solver table directory (default: next to the executable)")
    ap.add_argument("--quiet", action="store_true", help="only print one line per cube")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    args = ["--tables", a.tables] if a.tables else []
    print(f"starting {a.exe} --dry-run {' '.join(args)} ...")
    failures, lengths = 0, []

    api.start(a.exe, dry_run=True, args=args, timeouts=Timeouts(startup=120))
    try:
        count = 1 if (a.scramble or a.state) else a.count
        for k in range(count):
            if a.state:
                scramble, state = None, a.state
            else:
                scramble = a.scramble or random_scramble(a.length, rng)
                state = apply_moves(SOLVED, scramble)

            try:
                bitmaps = encode(state)
            except ValueError as e:
                print(f"cannot encode the state as bitmaps: {e}")
                failures += 1
                continue
            # Hand the faces over the way the camera code would: one side at a time.
            for side, colors in zip(FACE_ORDER, to_faces(bitmaps)):
                api.submit_face(side, colors)
            t0 = time.monotonic()
            try:
                solution = api.solve()
            except RobotError as e:
                print(f"solver rejected the state: {e.code} {e.message}")
                api.reset_faces()
                failures += 1
                continue
            dt = time.monotonic() - t0
            final = apply_moves(state, solution)
            ok = is_solved(final)
            failures += not ok
            lengths.append(len(solution))

            if a.quiet:
                print(f"{k + 1:4}: {'OK  ' if ok else 'FAIL'} {len(solution):2} moves  {' '.join(solution)}")
                continue
            if scramble:
                print(f"\nscramble ({len(scramble.split())} moves): {scramble}")
            print(f"state: {state}\n{to_net(state)}\n")
            print(f"sent as bitmaps: SOLVE {bitmaps.hex()}\n")
            print(f"solution ({len(solution)} moves, {dt:.3f} s incl. dry-run): {' '.join(solution)}\n")
            print(f"after applying the solution (independent model):\n{to_net(final)}\n")
            print("SOLVED" if ok else "NOT SOLVED")
    finally:
        api.stop()

    if count > 1 or a.quiet:
        avg = sum(lengths) / len(lengths) if lengths else 0
        print(f"\n{count - failures}/{count} solved, average {avg:.2f} moves, longest {max(lengths, default=0)}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
