# HAL module for the Raspberry Pi Camera Module v2.1.
# BeagleY-AI must run 'beagle-camera-setup' before the code works
import subprocess
from pathlib import Path

import cv2
import numpy as np

import sys


camera_path = "/dev/video-imx219-cam0"
subdev_path = "/dev/v4l-imx219-subdev0"

WIDTH, HEIGHT = 1920, 1080
RAW_FILE = "capture.raw"
OUT_FILE = "test_capture.jpg"

# The IMX219 stream is Bayer data. This is the debayer preset the controller
# passes in; it is also the default when capture_image() is called directly.
BAYER_CONVERSION = cv2.COLOR_BayerBG2BGR


def run_command(command: list[str]) -> None:
    subprocess.run(command, check=True)


class Pi21camera:

    def __init__(
        self,
        path: str = camera_path,
        subdev: str = subdev_path,
        raw_file: str = RAW_FILE,
    ) -> None:
        self.camera = path
        self.subdev = subdev
        self.raw_file = Path(raw_file)

    def __del__(self) -> None:
        return

    # Grabs one raw Bayer frame and returns the bytes as a NumPy array.
    def capture_raw(self) -> np.ndarray:
        run_command([
            "v4l2-ctl",
            "-d",
            self.subdev,
            "--set-ctrl=exposure=1759,analogue_gain=100",
        ])

        run_command([
            "v4l2-ctl",
            "-d",
            self.camera,
            f"--set-fmt-video=width={WIDTH},height={HEIGHT},pixelformat=RGGB",
            "--stream-mmap",
            "--stream-count=1",
            f"--stream-to={self.raw_file}",
        ])

        raw = np.fromfile(self.raw_file, dtype=np.uint8)
        if raw.size != WIDTH * HEIGHT:
            raise RuntimeError(f"Unexpected raw frame size: {raw.size}")
        return raw

    # Returns a dictionary containing the debayered BGR image bytes and metadata.
    # Only the debayer happens here -- gains/contrast belong to the controller
    # presets. bayer_conversion selects the pattern (see BAYER_CONVERSION).
    # Use np.frombuffer(frame["data"], dtype=np.uint8).reshape(
    #     frame["height"], frame["width"], 3
    # ) to turn the data into a NumPy image.
    def capture_image(self, bayer_conversion: int = BAYER_CONVERSION) -> dict:
        bayer = self.capture_raw().reshape(HEIGHT, WIDTH)
        bgr = cv2.cvtColor(bayer, bayer_conversion)

        return {
            "data": bgr.tobytes(),
            "width": WIDTH,
            "height": HEIGHT,
            "format": "BGR888",
        }


# Alternate spelling for callers that include the dot in the camera name.
Pi2_1camera = Pi21camera


# example usage
if __name__ == "__main__":
    frame = Pi21camera().capture_image()
    image = np.frombuffer(frame["data"], dtype=np.uint8).reshape(
        frame["height"], frame["width"], 3
    )

    if len(sys.argv) > 1 and sys.argv[1].endswith(".jpg"):
        OUT_FILE = sys.argv[1]
    
    cv2.imwrite(OUT_FILE, image)
    print(f"Saved {OUT_FILE}")
    
