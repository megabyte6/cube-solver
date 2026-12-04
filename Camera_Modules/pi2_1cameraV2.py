# HAL module for the Raspberry Pi Camera Module v2.1 (IMX219) on BeagleY-AI.
# BeagleY-AI must run 'beagle-camera-setup' before this works.
#
# Pipeline: configure sensor -> stream -> keep the last frame -> subtract the
# black pedestal -> debayer -> white balance -> gamma -> saturation.
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np


camera_path = "/dev/video-imx219-cam0"
subdev_path = "/dev/v4l-imx219-subdev0"

WIDTH, HEIGHT = 1920, 1080
RAW_FILE = "capture.raw"
OUT_FILE = "test_capture.jpg"
CAPTURE_COUNT = 5
OUTPUT_DIR = Path(__file__).resolve().parent.parent / "pi"

# RGGB == COLOR_BayerBG2BGR
BAYER_CONVERSION = cv2.COLOR_BayerBG2BGR

# Camera Tuning
PIXEL_FORMAT = "RGGB"   # 8-bit Bayer; the only raw format the CSI path delivers
EXPOSURE = 2470         # line times. ceiling = height + vblank - 4 -> 2476 here
ANALOGUE_GAIN = 220     # 0..232; 256/(256-code) -> 220 = 7.11x
VBLANK = 1400           # trades frame rate for integration time (~21 fps)
STREAM_SKIP = 3         # discard the unsettled frames after stream-on
STREAM_COUNT = 4        # capture this many, keep the last

# Timeouts (seconds). v4l2-ctl blocks forever if the pipeline never fills a
# buffer, so nothing is allowed to run unbounded.
CFG_TIMEOUT = 10.0
STREAM_TIMEOUT = 20.0

BLACK_LEVEL = 16.0      # IMX219 optical black pedestal, 8-bit

# Post-processing
LOOK = {
    "wb_gains": (1.38, 0.78, 1.01),
    "gamma": 0.55,
    "saturation": 1.20,
}


class CaptureError(RuntimeError):
    """v4l2-ctl failed, timed out, or produced the wrong amount of data."""


def run_command(command: list[str], timeout: float = CFG_TIMEOUT) -> str:
    """Run a command, never block forever, and surface its stderr on failure."""
    try:
        proc = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        raise CaptureError(
            f"timed out after {timeout:.0f}s: {' '.join(command)}"
        ) from None
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or "").strip().splitlines()
        raise CaptureError(
            f"exit {proc.returncode}: {' '.join(command)}"
            + (f"\n    {detail[-1]}" if detail else "")
        )
    return proc.stdout


def apply_look(bgr: np.ndarray, look: dict = None) -> np.ndarray:
    """White balance -> gamma -> saturation. Input/output are uint8 BGR."""
    look = LOOK if look is None else look

    img = bgr.astype(np.float32)

    gains = look.get("wb_gains")
    if gains is not None:
        img *= np.asarray(gains, dtype=np.float32).reshape(1, 1, 3)
        img = np.clip(img, 0, 255)

    gamma = look.get("gamma")
    if gamma is not None:
        img = 255.0 * np.power(img / 255.0, gamma)

    out = np.clip(img, 0, 255).astype(np.uint8)

    saturation = look.get("saturation")
    if saturation is not None:
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[:, :, 1] = np.clip(hsv[:, :, 1] * saturation, 0, 255)
        out = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)

    return out


class Pi21cameraV2:

    def __init__(
        self,
        path: str = camera_path,
        subdev: str = subdev_path,
        raw_file: str = RAW_FILE,
        pixel_format: str = PIXEL_FORMAT,
        exposure: int = EXPOSURE,
        analogue_gain: int = ANALOGUE_GAIN,
        vblank: int | None = VBLANK,
        width: int = WIDTH,
        height: int = HEIGHT,
        apply_look: bool = True,
        stream_skip: int = STREAM_SKIP,
        stream_count: int = STREAM_COUNT,
    ) -> None:
        self.camera = path
        self.subdev = subdev
        self.raw_file = Path(raw_file)
        self.pixel_format = pixel_format
        self.exposure = exposure
        self.analogue_gain = analogue_gain
        self.vblank = vblank
        self.width = width
        self.height = height
        self.apply_look = apply_look
        self.stream_skip = stream_skip
        self.stream_count = stream_count

    def __del__(self) -> None:
        return

    # Format, then vblank, then exposure/gain
    def configure(self) -> None:
        run_command([
            "v4l2-ctl",
            "-d",
            self.camera,
            (f"--set-fmt-video=width={self.width},height={self.height},"
             f"pixelformat={self.pixel_format}"),
        ])

        if self.vblank is not None:
            run_command([
                "v4l2-ctl", "-d", self.subdev,
                f"--set-ctrl=vertical_blanking={self.vblank}",
            ])

        run_command([
            "v4l2-ctl", "-d", self.subdev,
            f"--set-ctrl=exposure={self.exposure},analogue_gain={self.analogue_gain}",
        ])

    # Grabs one Bayer frame and returns the bytes as a flat uint8 array.
    def capture_raw(self) -> np.ndarray:
        self.configure()

        # Never let a stale file from a previous run look like a success.
        self.raw_file.unlink(missing_ok=True)

        command = [
            "v4l2-ctl",
            "-d",
            self.camera,
            "--stream-mmap",
            f"--stream-count={self.stream_count}",
            f"--stream-to={self.raw_file}",
        ]
        if self.stream_skip:
            command.insert(4, f"--stream-skip={self.stream_skip}")

        run_command(command, timeout=STREAM_TIMEOUT)

        if not self.raw_file.exists():
            raise CaptureError(
                f"v4l2-ctl reported success but wrote no data to {self.raw_file}"
            )

        frame_bytes = self.width * self.height
        raw = np.fromfile(self.raw_file, dtype=np.uint8)
        if raw.size < frame_bytes:
            raise CaptureError(
                f"short read: {raw.size} bytes, expected at least {frame_bytes} "
                f"for {self.width}x{self.height} {self.pixel_format}"
            )
        # v4l2-ctl appends every captured frame to the file; keep the last one.
        return raw[-frame_bytes:]

    # Raw Bayer -> debayered BGR, with the black pedestal removed.
    def debayer(self, raw: np.ndarray, bayer_conversion: int = BAYER_CONVERSION) -> np.ndarray:
        signal = np.clip(raw.astype(np.int32) - int(BLACK_LEVEL), 0, None)
        bayer = (signal * (255.0 / (255 - BLACK_LEVEL))).astype(np.uint8)
        return cv2.cvtColor(bayer.reshape(self.height, self.width), bayer_conversion)

    # Returns a dictionary containing the BGR image bytes and metadata.
    # Use np.frombuffer(frame["data"], dtype=np.uint8).reshape(
    #     frame["height"], frame["width"], 3
    # ) to turn the data into a NumPy image.
    def capture_image(self, bayer_conversion: int = BAYER_CONVERSION) -> dict:
        bgr = self.debayer(self.capture_raw(), bayer_conversion)

        if self.apply_look:
            bgr = apply_look(bgr, LOOK)

        return {
            "data": bgr.tobytes(),
            "width": self.width,
            "height": self.height,
            "format": "BGR888",
        }


def save_image(image: np.ndarray, output_file: Path) -> None:
    if not cv2.imwrite(str(output_file), image):
        raise RuntimeError(f"Could not save {output_file}")


# Alternate spellings for callers that include the dot in the camera name.
Pi2_1cameraV2 = Pi21cameraV2


def capture_images(label: str) -> None:
    if not label or Path(label).name != label or label in (".", ".."):
        raise ValueError("The label must be a filename stem, such as 'blue'")

    output_dir = OUTPUT_DIR
    output_dir.mkdir(parents=True, exist_ok=True)
    camera = Pi21cameraV2()
    for number in range(1, CAPTURE_COUNT + 1):
        frame = camera.capture_image()
        image = np.frombuffer(frame["data"], dtype=np.uint8).reshape(
            frame["height"], frame["width"], 3
        )
        output_file = output_dir / f"{label}{number}.jpg"
        save_image(image, output_file)
        print(f"Saved {output_file}")


# example usage
if __name__ == "__main__":
    if len(sys.argv) > 1 and not sys.argv[1].endswith(".jpg"):
        capture_images(sys.argv[1])
    else:
        if len(sys.argv) > 1:
            OUT_FILE = sys.argv[1]
        frame = Pi21cameraV2().capture_image()
        image = np.frombuffer(frame["data"], dtype=np.uint8).reshape(
            frame["height"], frame["width"], 3
        )

        save_image(image, Path(OUT_FILE))
        print(f"Saved {OUT_FILE}")
