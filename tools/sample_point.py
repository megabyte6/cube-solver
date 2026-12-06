#!/usr/bin/env python3
"""Sample colour points from a JPEG, write the values to JSON, box them on a copy.

    python tools/sample_point.py h7/blue2.jpg
    python tools/sample_point.py --points points.txt h7/
    python tools/sample_point.py h7 h7_points.txt blue orange
    python tools/sample_point.py h7 h7_points.txt h7_capture.jpg blue orange

For one image, points come from a sidecar file with the same stem as the image:

    h7/blue2.jpg  ->  h7/blue2.txt

containing a list of points, in any of these shapes (the parser just looks for
number pairs inside ( ) or [ ]):

    [
    (x1, y1),
    (x2, y2),
    (x3, y3)
    ]

Everything after a # is ignored, so you can leave yourself notes.

In batch mode, pass one points file and a folder. That same set of points is
used for every JPG in the folder.

Outputs, next to each input image:

    h7/blue2_samples.json   every measured value, one record per point
    h7/blue2_values.json    just (index, r, g) -- the features the classifier uses
    h7/blue2_samples.jpg    the frame with a numbered box on each point

H7 images use a 7 px window; Pi and unassigned images use an 11 px window.
Paired-color mode selects the window from its explicit camera argument.
The paired-color form reads six positions, samples the matching JPG (or the
specified JPG), and saves the first and last three values under their colors
in datapoints/<camera>/<color>/.
"""
from __future__ import annotations

import datetime as dt
import json
import math
import re
import sys
from pathlib import Path

import cv2
import numpy as np


BOX_SIZE = 11
CAMERA_BOX_SIZES = {"h7": 7, "pi": BOX_SIZE}
MAX_POINTS = 64
DATA_ROOT = Path(__file__).resolve().parent.parent / "datapoints"

POINT_RE = re.compile(r"[\(\[]\s*(-?\d+)\s*,\s*(-?\d+)\s*[\)\]]")


def parse_points(path: Path) -> list[tuple[int, int]]:
    """Read (x, y) pairs out of a loosely-formatted text file."""
    text = path.read_text(encoding="utf-8", errors="replace")
    text = "\n".join(line.split("#", 1)[0] for line in text.splitlines())

    points = [(int(m.group(1)), int(m.group(2))) for m in POINT_RE.finditer(text)]
    if not points:
        raise ValueError(f"no points found in {path}. Expected lines like '(x, y)'.")
    if len(points) > MAX_POINTS:
        raise ValueError(f"{path} has {len(points)} points, max is {MAX_POINTS}")
    return points


def _patch(img: np.ndarray, x: int, y: int, size: int):
    """The size x size window centred on (x, y), clamped to the frame."""
    height, width = img.shape[:2]
    half = size // 2
    x0, x1 = x - half, x + half + 1
    y0, y1 = y - half, y + half + 1

    x0, x1 = max(0, x0), min(width, x1)
    y0, y1 = max(0, y0), min(height, y1)

    patch = img[y0:y1, x0:x1].reshape(-1, 3).astype(np.float32)
    return patch, [x0, y0, x1 - x0, y1 - y0]


def sample_box(img: np.ndarray, x: int, y: int, index: int,
               box_size: int = BOX_SIZE) -> dict:
    """Measure a square window centred on (x, y). img is BGR uint8."""
    height, width = img.shape[:2]
    if not (0 <= x < width and 0 <= y < height):
        raise ValueError(f"point {index} ({x}, {y}) is outside the {width}x{height} image")

    patch, roi = _patch(img, x, y, box_size)
    if patch.size == 0:
        raise ValueError(f"point {index} ({x}, {y}) produced an empty sample box")

    std_bgr = patch.std(axis=0)
    x0, y0, w, h = roi
    median_bgr = np.median(patch, axis=0)

    b, g, r = (float(v) for v in median_bgr)
    total = r + g + b
    chroma_r, chroma_g = (float("nan"), float("nan")) if total <= 1e-6 else (r / total, g / total)

    hsv = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0]

    sample = {
        "index": index,
        "x": x,
        "y": y,
        "box": box_size,
        "roi": [x0, y0, w, h],
        "n": int(patch.shape[0]),
        "rgb": [round(r), round(g), round(b)],
        "bgr": [round(b), round(g), round(r)],
        "hex": "#%02X%02X%02X" % (round(r), round(g), round(b)),
        "r": round(chroma_r, 4),
        "g": round(chroma_g, 4),
        "lum": round(float(0.114 * b + 0.587 * g + 0.299 * r), 1),
        "hsv": [int(hsv[0]), int(hsv[1]), int(hsv[2])],
        "std": [round(float(v), 2) for v in (std_bgr[2], std_bgr[1], std_bgr[0])],
    }
    return sample


def annotate(img: np.ndarray, samples: list[dict]) -> np.ndarray:
    """A copy of the frame with a numbered box on every sampled point."""
    canvas = img.copy()
    width = canvas.shape[1]

    thickness = max(1, int(round(width / 700.0)))
    label_scale = max(0.3, min(0.8, width / 1000.0))
    gap = max(2, thickness * 3)

    for s in samples:
        x0, y0, w, h = s["roi"]
        # grow the outline so a small sample box is still visible
        pad = max(thickness + 1, w // 4)
        colour = (0, 200, 0)

        cv2.rectangle(canvas, (x0 - pad, y0 - pad), (x0 + w + pad, y0 + h + pad),
                      colour, thickness)

        label = str(s["index"])
        (_, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, label_scale,
                                     max(1, thickness - 1))
        ly = y0 - pad - gap
        if ly - th < 0:                      # no room above: put it inside, top-left
            ly = y0 - pad + th + 2
        cv2.putText(canvas, label, (max(0, x0 - pad), ly),
                    cv2.FONT_HERSHEY_SIMPLEX, label_scale, colour,
                    max(1, thickness - 1), cv2.LINE_AA)

    return canvas


def process_image(src: Path, points: list[tuple[int, int]],
                  box_size: int = BOX_SIZE) -> None:
    img = cv2.imread(str(src), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError(f"could not read {src}")

    samples = [
        sample_box(img, x, y, i, box_size)
        for i, (x, y) in enumerate(points)
    ]
    out_img = src.with_name(f"{src.stem}_samples.jpg")
    out_json = src.with_name(f"{src.stem}_samples.json")
    out_rg = src.with_name(f"{src.stem}_values.json")

    if not cv2.imwrite(str(out_img), annotate(img, samples),
                       [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise OSError(f"could not write {out_img}")

    height, width = img.shape[:2]
    payload = {
        "image": src.name,
        "image_width": width,
        "image_height": height,
        "box_size": box_size,
        "timestamp": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "points": samples,
    }
    out_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    # compact companion file: just the features the classifier uses
    rg = {
        "image": src.name,
        "points": [{"index": s["index"], "r": s["r"], "g": s["g"]} for s in samples],
    }
    out_rg.write_text(json.dumps(rg, indent=2), encoding="utf-8")


def _image_box_size(src: Path) -> int:
    directory = src.parent.name.lower()
    if directory.endswith("_img"):
        directory = directory[:-4]
    return CAMERA_BOX_SIZES.get(directory, BOX_SIZE)


def process_color_pair(camera: str, points_file: str, first_color: str,
                       second_color: str, image_file: str = None) -> None:
    """Split six sampled points between two color training files."""
    if camera not in ("h7", "pi"):
        raise ValueError(f"camera must be 'h7' or 'pi', not {camera!r}")

    colors = (first_color, second_color)
    if first_color == second_color:
        raise ValueError("the two colors must be different")
    if any(not color or color in (".", "..") or Path(color).name != color
           for color in colors):
        raise ValueError("color names must be simple folder names")

    positions_path = Path(points_file)
    points = parse_points(positions_path)
    if len(points) != 6:
        raise ValueError(
            f"{positions_path} must contain exactly 6 points; found {len(points)}"
        )

    image_path = Path(image_file) if image_file else positions_path.with_suffix(".jpg")
    img = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError(f"could not read {image_path}")

    box_size = CAMERA_BOX_SIZES[camera]
    samples = [
        sample_box(img, x, y, i, box_size)
        for i, (x, y) in enumerate(points)
    ]
    if any(not math.isfinite(s["r"]) or not math.isfinite(s["g"])
           for s in samples):
        raise ValueError("one or more points produced invalid color values")

    filename = f"{second_color}_{first_color}_values.json"
    for color, group in ((first_color, samples[:3]), (second_color, samples[3:])):
        output_path = DATA_ROOT / camera / color / filename
        output_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "image": image_path.name,
            "points": [
                {"index": i, "r": sample["r"], "g": sample["g"]}
                for i, sample in enumerate(group)
            ],
        }
        output_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def main() -> int:
    if len(sys.argv) in (5, 6):
        try:
            if len(sys.argv) == 6:
                camera, points_file, image_file, first_color, second_color = sys.argv[1:]
            else:
                camera, points_file, first_color, second_color = sys.argv[1:]
                image_file = None
            process_color_pair(
                camera, points_file, first_color, second_color, image_file
            )
        except (OSError, ValueError) as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 1
        return 0

    if len(sys.argv) == 2:
        src = Path(sys.argv[1])
        points_file = src.with_suffix(".txt")
        if not points_file.exists():
            print(f"error: {points_file} not found (expected one point per line, e.g. '(812, 341)')",
                  file=sys.stderr)
            return 1
        sources = [src]
    elif len(sys.argv) == 4 and sys.argv[1] == "--points":
        points_file = Path(sys.argv[2])
        folder = Path(sys.argv[3])
        if not folder.is_dir():
            print(f"error: {folder} is not a folder", file=sys.stderr)
            return 1
        sources = sorted(
            path for path in folder.iterdir()
            if path.is_file()
            and path.suffix.lower() in (".jpg", ".jpeg")
            and not path.stem.endswith("_samples")
        )
        if not sources:
            print(f"error: no JPG files found in {folder}", file=sys.stderr)
            return 1
    else:
        print("usage: python tools/sample_point.py <image.jpg>", file=sys.stderr)
        print("   or: python tools/sample_point.py --points <points.txt> <folder>",
              file=sys.stderr)
        print("   or: python tools/sample_point.py <h7|pi> <points.txt> <color1> <color2>",
              file=sys.stderr)
        print("   or: python tools/sample_point.py <h7|pi> <points.txt> <image.jpg> "
              "<color1> <color2>", file=sys.stderr)
        return 1

    try:
        points = parse_points(points_file)
        for src in sources:
            process_image(src, points, _image_box_size(src))
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
