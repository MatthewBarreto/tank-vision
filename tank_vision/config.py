"""Detector configuration.

All defaults here are PROPOSED starting points derived from the single HSV
sample reported on 2026-12-04 (H=178-179, S=255, V=169-170) plus synthetic
tests. They are not hardware-verified. Tune with scripts/diagnose.py on saved
Pi frames and record the result in docs/EXPERIMENTS.md.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, fields
import json
from pathlib import Path


@dataclass(frozen=True)
class ColorConfig:
    # OpenCV 8-bit hue runs 0..179 and red straddles the wrap point.
    # A band is described by its centre and half-width; color.py splits it.
    hue_center: int = 179
    hue_tolerance: int = 10
    sat_min: int = 100
    sat_max: int = 255
    val_min: int = 50
    val_max: int = 255
    open_kernel: int = 3   # removes isolated speckle first
    close_kernel: int = 9  # then bridges logo / highlight gaps inside the cup

    def __post_init__(self):
        if not 0 <= self.hue_center <= 179:
            raise ValueError("hue_center must be 0..179 (OpenCV 8-bit hue)")
        if not 0 <= self.hue_tolerance <= 89:
            raise ValueError("hue_tolerance must be 0..89")
        for lo, hi, name in ((self.sat_min, self.sat_max, "sat"), (self.val_min, self.val_max, "val")):
            if not 0 <= lo <= hi <= 255:
                raise ValueError(f"{name}_min/{name}_max must satisfy 0 <= min <= max <= 255")
        for k in (self.open_kernel, self.close_kernel):
            if k < 0:
                raise ValueError("kernel sizes must be >= 0 (0 disables)")


@dataclass(frozen=True)
class ShapeConfig:
    # Area as a fraction of the frame so thresholds survive a resolution change.
    min_area_fraction: float = 0.002   # 614 px at 640x480
    max_area_fraction: float = 0.60
    # Aspect = bounding-box height / width. A 16 oz cup body is roughly 1.4-1.8
    # upright; the range is wide to allow perspective and partial occlusion.
    min_aspect: float = 0.8
    max_aspect: float = 4.0
    expected_aspect: float = 1.6
    min_extent: float = 0.50    # area / bbox area; a tapered cup is ~0.75-0.9
    min_solidity: float = 0.80  # area / convex hull area
    expected_extent: float = 0.82
    min_score: float = 0.35


@dataclass(frozen=True)
class TrackerConfig:
    confirm_hits: int = 3        # consecutive matched frames before "confirmed"
    max_misses: int = 5          # frames to coast before "lost"
    min_iou: float = 0.2         # association gate
    smoothing: float = 0.5       # EMA weight on the new measurement (1 = no smoothing)


@dataclass(frozen=True)
class VisionConfig:
    color: ColorConfig = field(default_factory=ColorConfig)
    shape: ShapeConfig = field(default_factory=ShapeConfig)
    tracker: TrackerConfig = field(default_factory=TrackerConfig)

    @classmethod
    def from_dict(cls, data: dict) -> "VisionConfig":
        parts = {}
        for f, typ in (("color", ColorConfig), ("shape", ShapeConfig), ("tracker", TrackerConfig)):
            section = data.get(f, {})
            known = {x.name for x in fields(typ)}
            unknown = set(section) - known
            if unknown:
                raise ValueError(f"unknown {f} keys: {sorted(unknown)}")
            parts[f] = typ(**section)
        unknown_sections = set(data) - {"color", "shape", "tracker", "comment"}
        if unknown_sections:
            raise ValueError(f"unknown config sections: {sorted(unknown_sections)}")
        return cls(**parts)

    @classmethod
    def load(cls, path: str | Path) -> "VisionConfig":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))

    def to_dict(self) -> dict:
        return asdict(self)
