"""Fake C++ executor speaking the robot protocol, for testing Robot without the real program.

Usage: fake_executor.py [--no-ready] [--startup-delay S] [--hang-on CMD] [--die-on CMD]
                        [--reply-on CMD=LINE ...] [--garbage-on CMD]
"""

import argparse
import sys
import time

SOLVED = "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"
SOLVED_HEX = "ff0000000000" "00ff00000000" "0000ff000000" "000000ff0000" "00000000ff00" "0000000000ff"
FACES = set("UDLRFB")


def valid_move(m: str) -> bool:
    return len(m) in (1, 2) and m[0] in FACES and (len(m) == 1 or m[1] in "'2")


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--no-ready", action="store_true")
    p.add_argument("--startup-delay", type=float, default=0.0)
    p.add_argument("--hang-on", default="")
    p.add_argument("--die-on", default="")
    p.add_argument("--garbage-on", default="")
    p.add_argument("--reply-on", action="append", default=[])
    a = p.parse_args()
    canned = dict(r.split("=", 1) for r in a.reply_on)

    def reply(line: str) -> None:
        sys.stdout.write(line + "\n")
        sys.stdout.flush()

    print("fake executor starting", file=sys.stderr, flush=True)
    time.sleep(a.startup_delay)
    if a.no_ready:
        time.sleep(3600)
    reply("READY")

    for raw in sys.stdin:
        tokens = raw.split()
        cmd, args = (tokens[0], tokens[1:]) if tokens else ("", [])
        print(f"got {raw.strip()}", file=sys.stderr, flush=True)
        if cmd == a.hang_on:
            time.sleep(3600)
        if cmd == a.die_on:
            sys.exit(3)
        if cmd == a.garbage_on:
            reply("WHAT?")
            continue
        if cmd in canned:
            reply(canned[cmd])
            continue

        if cmd == "PING":
            reply("OK" if not args else "ERR BAD_ARGS PING takes no arguments")
        elif cmd == "MOVE":
            if not args:
                reply("ERR BAD_ARGS MOVE needs at least one move")
            elif not all(valid_move(m) for m in args):
                reply("ERR BAD_MOVE unsupported move")
            else:
                reply("OK")
        elif cmd == "SOLVE":
            if len(args) != 1:
                reply("ERR BAD_ARGS SOLVE needs exactly one cube state")
            elif len(args[0]) not in (54, 72):
                reply("ERR BAD_STATE wrong length")
            elif args[0] in (SOLVED, SOLVED_HEX):
                reply("OK")
            else:
                reply("OK R U R' U'")
        elif cmd == "QUIT":
            reply("OK")
            return 0
        else:
            reply(f"ERR BAD_COMMAND unknown command '{cmd}'")
    return 0


if __name__ == "__main__":
    sys.exit(main())
