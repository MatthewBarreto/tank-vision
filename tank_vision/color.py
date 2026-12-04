"""HSV colour segmentation.

Input frames are BGR (OpenCV order). Picamera2's "RGB888" format is stored as
B,G,R in memory, so cv2.COLOR_BGR2HSV is the correct conversion for it.
"""
from __future__ import annotations

import cv2
import numpy as np

from .config import ColorConfig


def hue_bands(center: int, tolerance: int) -> list[tuple[int, int]]:
    """Split a hue window into inclusive [lo, hi] bands on OpenCV's 0..179 circle.

    >>> hue_bands(179, 10)
    [(169, 179), (0, 9)]
    >>> hue_bands(60, 10)
    [(50, 70)]
    """
    lo, hi = center - tolerance, center + tolerance
    if lo < 0:
        return [(0, hi), (180 + lo, 179)]
    if hi > 179:
        return [(lo, 179), (0, hi - 180)]
    return [(lo, hi)]


def threshold(hsv: np.ndarray, cfg: ColorConfig) -> np.ndarray:
    """Raw binary mask (0/255) before morphology."""
    if hsv.ndim != 3 or hsv.shape[2] != 3 or hsv.dtype != np.uint8:
        raise ValueError("expected an HxWx3 uint8 HSV image")
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in hue_bands(cfg.hue_center, cfg.hue_tolerance):
        lower = np.array([lo, cfg.sat_min, cfg.val_min], np.uint8)
        upper = np.array([hi, cfg.sat_max, cfg.val_max], np.uint8)
        mask |= cv2.inRange(hsv, lower, upper)
    return mask


def _kernel(size: int):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size)) if size > 1 else None


def clean(mask: np.ndarray, cfg: ColorConfig) -> np.ndarray:
    """Open (drop speckle) then close (bridge gaps from logos and highlights)."""
    k = _kernel(cfg.open_kernel)
    if k is not None:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    k = _kernel(cfg.close_kernel)
    if k is not None:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def make_mask(bgr: np.ndarray, cfg: ColorConfig) -> tuple[np.ndarray, np.ndarray]:
    """Return (hsv, cleaned_mask) for a BGR frame."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return hsv, clean(threshold(hsv, cfg), cfg)


def sample_patch(hsv: np.ndarray, x: int, y: int, radius: int = 2) -> dict:
    """Median and spread of a small patch; one pixel is too noisy to tune from.

    Hue is reported as a circular quantity so 179 and 0 average to red, not cyan.
    """
    h, w = hsv.shape[:2]
    patch = hsv[max(0, y - radius):min(h, y + radius + 1), max(0, x - radius):min(w, x + radius + 1)]
    flat = patch.reshape(-1, 3).astype(np.float64)
    angles = flat[:, 0] * (2 * np.pi / 180)
    mean_angle = np.arctan2(np.sin(angles).mean(), np.cos(angles).mean())
    hue = int(round((mean_angle * 180 / (2 * np.pi)) % 180)) % 180
    return {"x": x, "y": y, "h": hue,
            "s": int(np.median(flat[:, 1])), "v": int(np.median(flat[:, 2])),
            "s_range": (int(flat[:, 1].min()), int(flat[:, 1].max())),
            "v_range": (int(flat[:, 2].min()), int(flat[:, 2].max())),
            "pixels": int(flat.shape[0])}


def suggest_range(samples: list[dict], hue_margin: int = 3, sat_margin: int = 40,
                  val_margin: int = 50) -> dict:
    """Suggest ColorConfig values from clicked patch samples of the TARGET only.

    Hue: circular mean of the samples, tolerance = largest deviation + margin.
    Sat/val: floors set below the lowest sampled value by a margin, because the
    shadowed side and edges of the object read lower than the lit face.
    Sample several spots (lit side, shadow side, near the edges) before trusting it.
    """
    if not samples:
        raise ValueError("need at least one sample")
    angles = np.array([s["h"] for s in samples], np.float64) * (2 * np.pi / 180)
    mean = np.arctan2(np.sin(angles).mean(), np.cos(angles).mean())
    center = int(round((mean * 180 / (2 * np.pi)) % 180)) % 180
    dev = max(min(abs(s["h"] - center), 180 - abs(s["h"] - center)) for s in samples)
    s_low = min(s.get("s_range", (s["s"],))[0] for s in samples)
    v_low = min(s.get("v_range", (s["v"],))[0] for s in samples)
    return {"hue_center": center, "hue_tolerance": int(min(89, dev + hue_margin)),
            "sat_min": int(max(0, s_low - sat_margin)), "val_min": int(max(0, v_low - val_margin))}
