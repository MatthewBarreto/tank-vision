"""Frame sources. Each yields (bgr_frame, stamp_ns, metadata).

Only PicameraSource touches hardware; it imports picamera2 lazily so the rest
of the package (and the tests) run on any laptop.
"""
from __future__ import annotations

from pathlib import Path
import time
from typing import Iterator

import cv2
import numpy as np

Frame = tuple[np.ndarray, int, dict]


class PicameraSource:
    """Picamera2 capture. "RGB888" arrays are B,G,R in memory = OpenCV BGR."""

    def __init__(self, width: int = 640, height: int = 480, rotate180: bool = False,
                 controls: dict | None = None):
        self.size = (width, height)
        self.rotate180 = rotate180
        self.controls = controls or {}
        self._camera = None

    def __enter__(self):
        from picamera2 import Picamera2
        from libcamera import Transform
        self._camera = Picamera2()
        config = self._camera.create_preview_configuration(
            main={"format": "RGB888", "size": self.size},
            transform=Transform(hflip=int(self.rotate180), vflip=int(self.rotate180)),
            controls=self.controls)
        self._camera.configure(config)
        self._camera.start()
        time.sleep(1.0)  # let auto-exposure / AWB settle before trusting colour
        return self

    def __exit__(self, *exc):
        if self._camera is not None:
            try:
                self._camera.stop()
            finally:
                self._camera.close()
                self._camera = None

    def __iter__(self) -> Iterator[Frame]:
        if self._camera is None:
            raise RuntimeError("use PicameraSource as a context manager")
        while True:
            request = self._camera.capture_request()
            try:
                frame = request.make_array("main").copy()
                meta = request.get_metadata()
            finally:
                request.release()
            stamp = int(meta.get("SensorTimestamp", 0)) or time.monotonic_ns()
            yield frame, stamp, meta


class ImageFolderSource:
    """Replay saved frames (*.jpg/*.png) in name order. Use for offline tuning."""

    def __init__(self, folder: str | Path, pattern: str = "*"):
        self.paths = sorted(p for p in Path(folder).glob(pattern)
                            if p.suffix.lower() in (".jpg", ".jpeg", ".png"))

    def __iter__(self) -> Iterator[Frame]:
        for i, p in enumerate(self.paths):
            frame = cv2.imread(str(p), cv2.IMREAD_COLOR)
            if frame is None:
                raise RuntimeError(f"could not read {p}")
            yield frame, i, {"path": str(p)}


class VideoSource:
    def __init__(self, path: str | Path):
        self.path = str(path)

    def __iter__(self) -> Iterator[Frame]:
        cap = cv2.VideoCapture(self.path)
        try:
            i = 0
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                yield frame, int(cap.get(cv2.CAP_PROP_POS_MSEC) * 1e6), {"index": i}
                i += 1
        finally:
            cap.release()
