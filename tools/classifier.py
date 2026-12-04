#!/usr/bin/env python3
"""Nearest-centroid colour lookup for the cube rig.

Reads only the <stem>_values.json files that tools/sample_point.py writes, one
folder per colour:

    datapoints/h7/blue/blue1_values.json
    datapoints/h7/green/green1_values.json
    ...

Every point is (r, g). The folder's average is that colour's centroid.

    python tools/classifier.py             # show the averages
    python tools/classifier.py 0.12 0.32   # distances from that (r, g)

Given a sample, the distance to every colour's average tells you which one it
is: smallest distance wins. Nothing is turned into a percentage -- the raw
distances are the whole answer, and they stay comparable across samples.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path


DATA_ROOT = Path(__file__).resolve().parent.parent / "datapoints"
CAMERA = "h7"          # switch to "pi" for the other rig


class Classifier:

    def __init__(self, camera: str = None, root: Path = None) -> None:
        # resolved at call time, not at import time, so the constant can be
        # changed and the model pointed at a different tree
        self.root = Path(root or DATA_ROOT) / (camera or CAMERA)
        self.averages: dict[str, tuple[float, float]] = {}
        self.counts: dict[str, int] = {}

        self._load()

    def _load(self) -> None:
        if not self.root.is_dir():
            raise FileNotFoundError(f"no data folder at {self.root}")

        for colour_dir in sorted(p for p in self.root.iterdir() if p.is_dir()):
            points = []
            for path in sorted(colour_dir.glob("*_values.json")):
                try:
                    data = json.loads(path.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    continue
                for point in data.get("points", []):
                    r, g = point.get("r"), point.get("g")
                    if isinstance(r, (int, float)) and isinstance(g, (int, float)):
                        points.append((float(r), float(g)))

            if not points:
                continue

            n = len(points)
            self.averages[colour_dir.name] = (
                sum(r for r, _ in points) / n,
                sum(g for _, g in points) / n,
            )
            self.counts[colour_dir.name] = n

        if not self.averages:
            raise ValueError(f"found no *_values.json points under {self.root}")

    def distances(self, r: float, g: float) -> dict[str, float]:
        """Distance from (r, g) to every colour's average, nearest first."""
        dist = {colour: math.dist((r, g), centre)
                for colour, centre in self.averages.items()}
        return dict(sorted(dist.items(), key=lambda kv: kv[1]))

    def nearest(self, r: float, g: float) -> tuple[str, float]:
        """Closest colour and its distance."""
        colour, distance = next(iter(self.distances(r, g).items()))
        return colour, distance

    def describe(self) -> str:
        if not self.averages:
            return "no data"

        width = max(len(c) for c in self.averages)
        lines = [
            f"{len(self.averages)} colours from {self.root}",
            "",
            f"{'colour':<{width}}  {'n':>4}  {'r':>7}  {'g':>7}",
        ]
        for colour, (r, g) in sorted(self.averages.items()):
            lines.append(f"{colour:<{width}}  {self.counts[colour]:>4}  "
                         f"{r:>7.4f}  {g:>7.4f}")
        return "\n".join(lines)


def main() -> int:
    if len(sys.argv) not in (1, 3):
        print("usage: python tools/classifier.py [R G]", file=sys.stderr)
        return 1

    try:
        model = Classifier()
    except (FileNotFoundError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    if len(sys.argv) == 1:
        print(model.describe())
        return 0

    try:
        r, g = float(sys.argv[1]), float(sys.argv[2])
    except ValueError:
        print("error: R and G must be numbers", file=sys.stderr)
        return 1

    for colour, distance in model.distances(r, g).items():
        print(f"{colour:<8} {distance:.4f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
