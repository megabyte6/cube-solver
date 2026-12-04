#HAL module for the openmv h7 camera

from openmv import Camera
from PIL import Image
import cv2
import numpy as np
import time
import sys
from pathlib import Path

camera_path = "/dev/ttyACM0"
OUT_FILE = "h7_capture.jpg"
CAPTURE_COUNT = 5
OUTPUT_DIR = Path(__file__).resolve().parent.parent / "h7"

internal_script = """
import sensor

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False)

while True:
    sensor.snapshot()
"""

class H7camera:

    camera = None

    def __init__(self, path: str = None) -> None:

        if path:
            self.camera = Camera(path)
        else:
            self.camera = Camera(camera_path)
        
        self.camera.connect()
        self.camera.stop()
        time.sleep(0.5)
        self.camera.disconnect()

        self.camera.connect()
        self.camera.stop()
        self.camera.exec(internal_script)

        return

    def __del__(self) -> None:
        if self.camera is not None:
            self.camera.disconnect()


    #returns a dictionary containing the image bytes and metadata
    # use image = np.frombuffer(frame["data"], dtype=np.uint8) to turn into np array
    def capture_image(self) -> dict:
        self.camera.streaming(True, raw=False, resolution=(512, 512))
        image = None
        while True:
            status = self.camera.read_status()

            if status.get("stream"):
                image = self.camera.read_frame()

                if image is not None:
                    break

            time.sleep(0.01)

        self.camera.streaming(False)
        
        return image


def frame_to_image(frame: dict) -> Image.Image:
    width, height = frame["width"], frame["height"]
    data = np.frombuffer(frame["data"], dtype=np.uint8)

    if data.size == width * height * 3:
        return Image.fromarray(data.reshape(height, width, 3), "RGB")
    elif data.size == width * height * 2:
        pixels = data.view("<u2").reshape(height, width)
        r = (((pixels >> 11) & 0x1F) * 255 // 31).astype(np.uint8)
        g = (((pixels >> 5) & 0x3F) * 255 // 63).astype(np.uint8)
        b = ((pixels & 0x1F) * 255 // 31).astype(np.uint8)
        return Image.fromarray(np.dstack((r, g, b)), "RGB")
    else:
        raise ValueError(
            f"Unexpected frame size: {data.size} bytes for {width}x{height}"
        )


def save_image(image: Image.Image, output_file: Path) -> None:
    bgr = cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR)
    if not cv2.imwrite(str(output_file), bgr):
        raise RuntimeError(f"Could not save {output_file}")


def capture_images(label: str) -> None:
    if not label or Path(label).name != label or label in (".", ".."):
        raise ValueError("The label must be a filename stem, such as 'blue'")

    output_dir = OUTPUT_DIR
    output_dir.mkdir(parents=True, exist_ok=True)
    camera = H7camera()
    for number in range(1, CAPTURE_COUNT + 1):
        image = frame_to_image(camera.capture_image())
        output_file = output_dir / f"{label}{number}.jpg"
        save_image(image, output_file)
        print(f"Saved {output_file}")


if __name__ == "__main__":
    if len(sys.argv) > 1 and not sys.argv[1].endswith(".jpg"):
        capture_images(sys.argv[1])
    else:
        frame = H7camera().capture_image()
        if len(sys.argv) > 1:
            OUT_FILE = sys.argv[1]
        save_image(frame_to_image(frame), Path(OUT_FILE))
        print(f"Saved {OUT_FILE}")
