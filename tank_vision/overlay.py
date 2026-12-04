"""Drawing helpers. Pure functions on a copy of the frame."""
from __future__ import annotations

import cv2
import numpy as np

from .detector import FrameResult
from .tracker import TrackState

GREEN, YELLOW, RED, GREY = (0, 255, 0), (0, 255, 255), (0, 0, 255), (160, 160, 160)


def draw(frame: np.ndarray, result: FrameResult, track: TrackState | None = None,
         show_rejected: bool = True) -> np.ndarray:
    out = frame.copy()
    if show_rejected:
        for c in result.candidates:
            if not c.accepted:
                cv2.rectangle(out, (c.x, c.y), (c.x + c.w, c.y + c.h), GREY, 1)
                cv2.putText(out, ",".join(c.reasons), (c.x, max(12, c.y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, GREY, 1)
    if result.best is not None:
        b = result.best
        cv2.rectangle(out, (b.x, b.y), (b.x + b.w, b.y + b.h), YELLOW, 1)
    if track is not None and track.box is not None and track.reportable:
        x, y, w, h = (int(round(v)) for v in track.box)
        color = GREEN if track.status == "confirmed" else RED
        cv2.rectangle(out, (x, y), (x + w, y + h), color, 2)
        cv2.circle(out, (x + w // 2, y + h // 2), 4, color, -1)
        cv2.putText(out, f"CUP #{track.track_id} {track.status}", (x, max(20, y - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return out
