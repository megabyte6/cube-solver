"""Camera controller for the cube-solver rig.

Brings up both cameras (Raspberry Pi Camera Module v2.1 + OpenMV H7), grabs a
frame from each, and converts each frame into a BGR image using that camera's
preset.

The camera modules stay thin HALs: they hand back one frame (the Pi module
debayers with the preset it is given). All the per-camera settings live in
PRESETS below.

    python camera_controller.py        # capture from both and save PNGs
"""
from __future__ import annotations

import importlib.util
from pathlib import Path

import cv2
import numpy as np

_MODULES = Path(__file__).resolve().parent / "Camera_Modules"

# Per-camera presets. The Pi's Bayer pattern conversion is passed to its HAL;
# that HAL handles capture, debayering, and its image look.
PRESETS = {
    "pi2.1": {
        "bayer_conversion": cv2.COLOR_BayerBG2BGR,
    },
    "h7": {
        "pixel_format": "RGB565",
    },
}

FRAME_FILES = {
    "pi2.1": "pi2.1_frame.png",
    "h7": "h7_frame.png",
}


def _load(name: str, filename: str):
    """Load a module by file path (handles filenames that aren't identifiers)."""
    spec = importlib.util.spec_from_file_location(name, str(_MODULES / filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Load the Pi camera v2 HAL by path from Camera_Modules.
pi2_1 = _load("pi2_1cameraV2", "pi2_1cameraV2.py")

try:
    h7 = _load("h7camera", "h7camera.py")
    _H7_IMPORT_ERROR = None
except Exception as exc:            # openmv package / device not present
    h7 = None
    _H7_IMPORT_ERROR = exc


def _rgb565_to_bgr(data: np.ndarray, width: int, height: int) -> np.ndarray:
    """OpenMV RGB565 (little-endian uint16) -> BGR888."""
    pixels = data.view(np.uint16).reshape(height, width)   # uint16 keeps *255 in range
    r = (((pixels >> 11) & 0x1F) * 255 // 31).astype(np.uint8)
    g = (((pixels >> 5) & 0x3F) * 255 // 63).astype(np.uint8)
    b = ((pixels & 0x1F) * 255 // 31).astype(np.uint8)
    return np.dstack((b, g, r))


def frame_to_bgr(frame: dict, preset: dict) -> np.ndarray:
    """Turn a camera frame dict into a BGR NumPy image."""
    width, height = frame["width"], frame["height"]
    data = np.frombuffer(frame["data"], dtype=np.uint8)
    fmt = frame.get("format")
    if not isinstance(fmt, str) or not fmt:
        if data.size == width * height * 3:
            fmt = "RGB888"
        elif data.size == width * height * 2:
            fmt = preset.get("pixel_format")
        else:
            raise ValueError(
                f"Unexpected frame size: {data.size} bytes for {width}x{height}"
            )
    fmt = fmt.upper() if isinstance(fmt, str) else ""

    if fmt in ("BGR888", "BGR"):
        return data.reshape(height, width, 3)
    if fmt in ("RGB888", "RGB"):
        return data.reshape(height, width, 3)[:, :, ::-1].copy()
    if fmt.startswith("RGB565"):
        return _rgb565_to_bgr(data, width, height)
    raise ValueError(f"Unsupported frame format: {fmt or 'unknown'}")


class CameraController:

    def __init__(self, cameras: tuple[str, ...] = ("pi2.1", "h7")) -> None:
        self.cameras = {}
        if "pi2.1" in cameras:
            self.cameras["pi2.1"] = pi2_1.Pi21cameraV2()
        if "h7" in cameras:
            if h7 is None:
                print(f"[controller] skipping h7: {_H7_IMPORT_ERROR}")
            else:
                self.cameras["h7"] = h7.H7camera()

    def __del__(self) -> None:
        return

    # Capture one frame from a named camera and return the BGR image.
    def capture_image(self, name: str) -> np.ndarray:
        preset = PRESETS[name]
        camera = self.cameras[name]

        if name == "pi2.1":
            # the module debayers using the preset we pass it
            frame = camera.capture_image(preset["bayer_conversion"])
        else:
            frame = camera.capture_image()

        return frame_to_bgr(frame, preset)

    # Capture from every camera at once -> {"pi2.1": <bgr>, "h7": <bgr>}
    def capture_all(self) -> dict:
        return {name: self.capture_image(name) for name in self.cameras}

    def save(self, images: dict) -> None:
        for name, image in images.items():
            cv2.imwrite(FRAME_FILES[name], image)
            print(f"[controller] saved {FRAME_FILES[name]}")


if __name__ == "__main__":
    controller = CameraController()
    images = controller.capture_all()
    controller.save(images)


