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


def draw_targeting(out: np.ndarray, reticle: tuple[float, float], command=None, hit_flash: bool = False,
                   on_target: bool = False) -> np.ndarray:
    """Crosshair, follow request and HIT banner, drawn in place on an overlay frame."""
    rx, ry = int(round(reticle[0])), int(round(reticle[1]))
    c = RED if hit_flash else (GREEN if on_target else (255, 255, 255))
    cv2.line(out, (rx - 15, ry), (rx + 15, ry), c, 2)
    cv2.line(out, (rx, ry - 15), (rx, ry + 15), c, 2)
    cv2.circle(out, (rx, ry), 6, c, 1)
    if command is not None:
        cv2.putText(out, f"{command.mode} turn={command.turn:+.2f} fwd={command.forward:+.2f}",
                    (10, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    if hit_flash:
        cv2.putText(out, "HIT", (rx + 20, ry - 20), cv2.FONT_HERSHEY_SIMPLEX, 1.0, RED, 3)
    return out
