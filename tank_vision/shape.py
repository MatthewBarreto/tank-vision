"""Contour measurement and cup-shape gating.

Every contour gets a ShapeResult with the measured values and the list of rules
it failed, so "no cup" is never silent: the caller can log *why*.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from .config import ObjectModelConfig, ShapeConfig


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
    taper: float | None = None        # mask width near top / near bottom
    distance_m: float | None = None   # from the object model, if enabled
    size_mismatch: float | None = None  # |ln(Z_from_height / Z_from_width)|
    red_box: tuple | None = None      # original red-mask box when x,y,w,h were grown to the whole cup
    lid_rows: int = 0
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
                f"score={self.score:.2f}"
                + (f" taper={self.taper:.2f}" if self.taper is not None else "")
                + (f" dist={self.distance_m:.2f}m" if self.distance_m is not None else "")
                + (f" lid={self.lid_rows}px" if self.red_box is not None else "")
                + (" edge" if self.touches_edge else ""))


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


def taper(mask: np.ndarray, r: ShapeResult, band: float = 0.15) -> float | None:
    """Ratio of mask width near the top to width near the bottom of the box."""
    if r.h < 8:
        return None
    sub = mask[r.y:r.y + r.h, r.x:r.x + r.w] > 0

    def width(row0, row1):
        rows = sub[row0:row1]
        return float(np.median(rows.sum(axis=1))) if rows.size else 0.0

    k = max(1, int(r.h * band))
    top, bottom = width(0, k), width(r.h - k, r.h)
    return top / bottom if bottom > 0 else None


def apply_object_model(r: ShapeResult, model: ObjectModelConfig) -> ShapeResult:
    """Pinhole size consistency + distance plausibility. Adds reasons in place."""
    if not model.enabled:
        return r
    if model.reject_truncated and r.touches_edge:
        r.reasons.append("truncated")
        return r
    if model.mode == "whole_cup" and model.require_lid and r.lid_rows == 0:
        r.reasons.append("no_lid")
    fy = model.fy_px or model.fx_px
    z_h = fy * model.red_height_m / r.h
    z_w = model.fx_px * model.red_width_m / r.w
    r.distance_m = float(np.sqrt(z_h * z_w))
    r.size_mismatch = float(abs(np.log(z_h / z_w)))
    if r.size_mismatch > np.log(1 + model.size_tolerance):
        r.reasons.append("size_mismatch")
    if not model.min_distance_m <= r.distance_m <= model.max_distance_m:
        r.reasons.append("implausible_distance")
    if model.min_taper > 0 and (r.taper is None or r.taper < model.min_taper):
        r.reasons.append("no_taper")
    return r


def grow_to_whole_cup(hsv: np.ndarray, mask: np.ndarray, r: ShapeResult,
                      model: ObjectModelConfig, max_up: float = 0.8, max_down: float = 0.6,
                      min_fill: float = 0.5, max_side_fill: float = 0.3) -> ShapeResult:
    """Extend the red box over the white lid above it (and a white base below).

    A row counts as lid if >= min_fill of the columns across the red box are
    low-saturation and bright AND the strips just left and right of the box are
    mostly NOT (<= max_side_fill). That contrast test stops the box growing into
    a white wall or table. Limitation: against a plain white background the lid
    cannot be separated from the wall, so no lid is found (see require_lid).
    """
    H, W = hsv.shape[:2]
    whiteish = (hsv[:, :, 1] <= model.lid_max_sat) & (hsv[:, :, 2] >= model.lid_min_val)
    x0, x1 = r.x, r.x + r.w
    side = max(3, r.w // 4)
    left = whiteish[:, max(0, x0 - side):x0]
    right = whiteish[:, x1:min(W, x1 + side)]

    def is_lid(y):
        inside = whiteish[y, x0:x1].mean() >= min_fill
        sides = [a[y].mean() for a in (left, right) if a.shape[1] > 0]
        return inside and bool(sides) and max(sides) <= max_side_fill

    def walk(start, step, limit):
        rows, gap, y = 0, 0, start
        while 0 <= y < H and rows + gap < limit:
            if is_lid(y):
                rows += 1 + gap
                gap = 0
            elif gap == 0 and rows > 0:
                gap = 1
            else:
                break
            y += step
        return rows

    up = walk(r.y - 1, -1, int(max_up * r.h))
    down = walk(r.y + r.h, 1, int(max_down * r.h))
    r.red_box = (r.x, r.y, r.w, r.h)
    r.lid_rows = up
    r.y -= up
    r.h += up + down
    return r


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


def analyse(mask: np.ndarray, cfg: ShapeConfig,
            model: ObjectModelConfig | None = None, hsv: np.ndarray | None = None) -> list[ShapeResult]:
    """Measure and gate every external contour. Sorted best-first."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    results = []
    for c in contours:
        r = measure(c, mask.shape)
        if r is not None:
            r = evaluate(r, mask.shape, cfg)
            r.taper = taper(mask, r)
            if model is not None and model.enabled and model.mode == "whole_cup" and hsv is not None:
                grow_to_whole_cup(hsv, mask, r, model)
            if model is not None:
                apply_object_model(r, model)
            results.append(r)
    results.sort(key=lambda r: (r.accepted, r.score, r.area), reverse=True)
    return results
