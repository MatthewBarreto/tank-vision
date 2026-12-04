"""Contour measurement and cup-shape gating.

Every contour gets a ShapeResult with the measured values and the list of rules
it failed, so "no cup" is never silent: the caller can log *why*.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from .config import ShapeConfig


@dataclass
class ShapeResult:
    x: int
    y: int
    w: int
    h: int
    area: float
    aspect: float      # h / w
    extent: float      # area / (w * h)
    solidity: float    # area / hull area
    touches_edge: bool
    score: float = 0.0
    reasons: list[str] = field(default_factory=list)

    @property
    def accepted(self) -> bool:
        return not self.reasons

    @property
    def center(self) -> tuple[float, float]:
        return (self.x + self.w / 2.0, self.y + self.h / 2.0)

    def summary(self) -> str:
        status = "ACCEPT" if self.accepted else "REJECT(" + ",".join(self.reasons) + ")"
        return (f"{status} bbox=({self.x},{self.y},{self.w},{self.h}) area={self.area:.0f} "
                f"aspect={self.aspect:.2f} extent={self.extent:.2f} solidity={self.solidity:.2f} "
                f"score={self.score:.2f}{' edge' if self.touches_edge else ''}")


def measure(contour: np.ndarray, frame_shape: tuple[int, int]) -> ShapeResult | None:
    area = float(cv2.contourArea(contour))
    x, y, w, h = cv2.boundingRect(contour)
    if w <= 0 or h <= 0:
        return None
    hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
    fh, fw = frame_shape[:2]
    return ShapeResult(
        x=x, y=y, w=w, h=h, area=area,
        aspect=h / w,
        extent=area / (w * h),
        solidity=area / hull_area if hull_area > 0 else 0.0,
        touches_edge=x <= 0 or y <= 0 or x + w >= fw or y + h >= fh,
    )


def score(r: ShapeResult, cfg: ShapeConfig) -> float:
    """0..1 closeness to an ideal upright cup. Used for ranking, not as a probability."""
    aspect_term = float(np.exp(-abs(np.log(max(r.aspect, 1e-6) / cfg.expected_aspect)) / 0.5))
    extent_term = max(0.0, 1.0 - abs(r.extent - cfg.expected_extent) / 0.4)
    solidity_term = min(1.0, max(0.0, (r.solidity - 0.5) / 0.45))
    return aspect_term * 0.4 + extent_term * 0.3 + solidity_term * 0.3


def evaluate(r: ShapeResult, frame_shape: tuple[int, int], cfg: ShapeConfig) -> ShapeResult:
    frame_area = float(frame_shape[0] * frame_shape[1])
    if r.area < cfg.min_area_fraction * frame_area:
        r.reasons.append("too_small")
    if r.area > cfg.max_area_fraction * frame_area:
        r.reasons.append("too_large")
    if r.aspect < cfg.min_aspect:
        r.reasons.append("too_wide")
    if r.aspect > cfg.max_aspect:
        r.reasons.append("too_tall")
    if r.extent < cfg.min_extent:
        r.reasons.append("low_extent")
    if r.solidity < cfg.min_solidity:
        r.reasons.append("low_solidity")
    r.score = score(r, cfg)
    if not r.reasons and r.score < cfg.min_score:
        r.reasons.append("low_score")
    return r


def analyse(mask: np.ndarray, cfg: ShapeConfig) -> list[ShapeResult]:
    """Measure and gate every external contour. Sorted best-first."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    results = []
    for c in contours:
        r = measure(c, mask.shape)
        if r is not None:
            results.append(evaluate(r, mask.shape, cfg))
    results.sort(key=lambda r: (r.accepted, r.score, r.area), reverse=True)
    return results
