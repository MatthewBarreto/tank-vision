"""Camera-only wall and obstacle sensing, plus "am I stuck?" detection.

The tank has no distance or bump sensor, so the camera stands in for one.

FloorSensor (free space ahead)
    Assumes the strip of floor right in front of the tank is clear, learns its
    colour every frame, then measures how far up the image that floor colour
    continues in three zones (left / centre / right). A wall, box or arena edge
    has a different colour or brightness, so the floor "stops" lower in the
    image when an obstacle is close. Output per zone: free fraction 0..1
    (1 = floor all the way up to the horizon line, 0 = blocked right in front).

    Limits (be honest about them): a wall the SAME colour as the floor is
    invisible to it, strong shadows and reflections look like obstacles, and if
    the tank is already nose-to-wall the "floor" sample is the wall. The stuck
    detector below covers that last case.

MotionMeter (stuck)
    Mean pixel change between frames ~0.25 s apart, on a small blurred grey
    image. Driving forward with almost no change in view = pushing a wall.

Everything is tunable through ObstacleConfig; none of the numbers have been
checked on the real arena yet.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

try:
    import cv2
except ImportError:  # tests that only use the dataclasses
    cv2 = None


@dataclass
class ObstacleConfig:
    work_width: int = 160          # frames are shrunk to this width first (speed on the Pi)
    horizon_frac: float = 0.45     # rows above this fraction of the height are ignored (far away / walls above floor)
    ref_rows_frac: float = 0.10    # bottom strip used as the floor colour sample
    ref_cols_frac: float = 0.40    # ...centre part of it
    color_tol: float = 18.0        # Lab distance still counted as floor (raise for patterned floors)
    tol_spread_k: float = 2.5      # tolerance also grows with how varied the floor sample is
    max_tol: float = 40.0
    column_percentile: float = 25  # zone free value = this percentile of its columns (low = cautious)
    gap_rows: int = 3              # non-floor stripes this tall (in the 160-px-wide work image) are bridged: tape lines, specks
    motion_interval_s: float = 0.25


@dataclass
class ObstacleReport:
    left: float
    centre: float
    right: float
    motion: float | None = None    # mean grey change (0..255) over motion_interval_s, None until known

    @property
    def freest_side(self) -> float:
        """+1 = more room on the right, -1 = more room on the left."""
        return 1.0 if self.right > self.left else -1.0

    @property
    def balance(self) -> float:
        """right - left, -1..1: positive means steer right to stay in open space."""
        return self.right - self.left


def _free_heights(floor: np.ndarray, gap_rows: int) -> np.ndarray:
    """For each column of a boolean floor mask (row 0 = horizon, last row = nearest),
    the fraction of rows from the bottom up that are floor before the first real gap."""
    rows, cols = floor.shape
    if gap_rows > 0:
        # Bridge short vertical gaps so a tape line does not look like a wall.
        floor = _close_vertical(floor, gap_rows)
    blocked = ~floor[::-1]                       # bottom row first
    any_block = blocked.any(axis=0)
    first = np.where(any_block, blocked.argmax(axis=0), rows)
    return first / float(rows)


def _close_vertical(mask: np.ndarray, gap: int) -> np.ndarray:
    """Fill vertical runs of False no longer than `gap` that have True on both sides."""
    out = mask.copy()
    rows = mask.shape[0]
    for g in range(1, gap + 1):
        for start in range(1, rows - g):
            run = ~mask[start:start + g].any(axis=0)
            fill = run & mask[start - 1] & mask[start + g]
            if fill.any():
                out[start:start + g, fill] = True
    return out


class FloorSensor:
    def __init__(self, cfg: ObstacleConfig | None = None):
        if cv2 is None:
            raise ImportError("FloorSensor needs OpenCV (cv2)")
        self.cfg = cfg or ObstacleConfig()

    def floor_mask(self, frame_bgr: np.ndarray) -> np.ndarray:
        c = self.cfg
        h, w = frame_bgr.shape[:2]
        sw = min(c.work_width, w)
        sh = max(8, int(round(h * sw / w)))
        small = cv2.resize(frame_bgr, (sw, sh), interpolation=cv2.INTER_AREA)
        small = cv2.GaussianBlur(small, (3, 3), 0)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)
        band = lab[int(sh * c.horizon_frac):]
        rr = max(2, int(band.shape[0] * c.ref_rows_frac / (1 - c.horizon_frac)))
        cw = max(2, int(sw * c.ref_cols_frac))
        x0 = (sw - cw) // 2
        ref = band[-rr:, x0:x0 + cw].reshape(-1, 3)
        centre = np.median(ref, axis=0)
        spread = np.median(np.linalg.norm(ref - centre, axis=1))
        tol = min(c.max_tol, c.color_tol + c.tol_spread_k * spread)
        dist = np.linalg.norm(band - centre, axis=2)
        return dist <= tol

    def measure(self, frame_bgr: np.ndarray) -> ObstacleReport:
        c = self.cfg
        mask = self.floor_mask(frame_bgr)
        free = _free_heights(mask, c.gap_rows)
        thirds = np.array_split(free, 3)
        z = [float(np.percentile(t, c.column_percentile)) for t in thirds]
        return ObstacleReport(left=z[0], centre=z[1], right=z[2])


class MotionMeter:
    """Mean grey-level change against a frame ~interval_s ago."""

    def __init__(self, interval_s: float = 0.25, size: tuple[int, int] = (80, 60)):
        if cv2 is None:
            raise ImportError("MotionMeter needs OpenCV (cv2)")
        self.interval_s = interval_s
        self.size = size
        self._ref = None
        self._ref_t: float | None = None
        self.value: float | None = None

    def update(self, frame_bgr: np.ndarray, now: float) -> float | None:
        g = cv2.cvtColor(cv2.resize(frame_bgr, self.size, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        g = cv2.GaussianBlur(g, (5, 5), 0).astype(np.int16)
        if self._ref is None:
            self._ref, self._ref_t = g, now
            return self.value
        if now - self._ref_t >= self.interval_s:
            self.value = float(np.mean(np.abs(g - self._ref)))
            self._ref, self._ref_t = g, now
        return self.value
