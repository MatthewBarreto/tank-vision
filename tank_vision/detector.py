"""Red cup detector: colour mask -> contours -> gated, ranked detections."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import color, shape
from .config import VisionConfig


@dataclass
class FrameResult:
    best: shape.ShapeResult | None      # highest-ranked accepted candidate
    candidates: list[shape.ShapeResult]  # all contours, accepted first
    mask: np.ndarray
    hsv: np.ndarray

    @property
    def found(self) -> bool:
        return self.best is not None

    def explain(self, limit: int = 3) -> str:
        """One-line reason for the result, for logs."""
        if self.best is not None:
            return self.best.summary()
        if not self.candidates:
            return "NO RED REGION (mask empty after cleanup)"
        return "NO CUP SHAPE: " + " | ".join(c.summary() for c in self.candidates[:limit])


class CupDetector:
    """Stateless per-frame detector. Tracking lives in tracker.py."""

    def __init__(self, config: VisionConfig | None = None):
        self.config = config or VisionConfig()

    def detect(self, bgr: np.ndarray) -> FrameResult:
        if bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8:
            raise ValueError("expected an HxWx3 uint8 BGR frame")
        hsv, mask = color.make_mask(bgr, self.config.color)
        candidates = shape.analyse(mask, self.config.shape, self.config.object_model, hsv)
        best = candidates[0] if candidates and candidates[0].accepted else None
        return FrameResult(best=best, candidates=candidates, mask=mask, hsv=hsv)
