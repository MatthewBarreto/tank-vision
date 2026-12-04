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
    # Narrowed after the first Pi run (2026-12-04): the cup sampled H 176-179,
    # S 253-255, V 136-170, while skin, brown doors and wood leaked in at
    # H 0-9 with S 100-180. Window = H 173-179 plus 0-1, S >= 180, V >= 60.
    hue_center: int = 177
    hue_tolerance: int = 4
    sat_min: int = 180
    sat_max: int = 255
    val_min: int = 60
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
    # upright, but only part of a printed holiday cup may be solid red.
    # Lowered from 0.8: on the Pi the cup's red region measured ~58x38 px
    # (h/w 0.65-0.75) for many seconds and was rejected as too_wide.
    min_aspect: float = 0.55
    max_aspect: float = 4.0
    expected_aspect: float = 1.6
    min_extent: float = 0.50    # area / bbox area; a tapered cup is ~0.75-0.9
    min_solidity: float = 0.80  # area / convex hull area
    expected_extent: float = 0.82
    min_score: float = 0.35


@dataclass(frozen=True)
class ObjectModelConfig:
    """Real-world size of the target, used to reject red things of the wrong size.

    Pinhole camera: an object H metres tall at distance Z appears h = fx * H / Z
    pixels tall. Width and height must imply the SAME distance (within
    size_tolerance), and that distance must be plausible. A red door, shirt or
    hand gives inconsistent or implausible distances and is rejected.

    red_height_m / red_width_m are the size of the SOLID RED REGION the camera
    sees, not the whole cup: on a printed holiday cup they can differ. MEASURE
    THEM; the defaults are placeholders and the model is disabled until set.
    fx_px must come from scripts/calibrate_focal.py (or a full calibration) at
    the resolution used for detection.
    """
    enabled: bool = False
    # "whole_cup": red_height_m/red_width_m are the WHOLE cup with lid (height,
    # widest diameter). The detector grows the red box upward over the white
    # lid (and down over a non-red base) before the size check, and with
    # require_lid=True a red blob with no white lid above it is rejected.
    # "red_region": the dimensions are the solid red area only.
    mode: str = "whole_cup"
    require_lid: bool = True
    lid_max_sat: int = 70          # lid pixels: low saturation ...
    lid_min_val: int = 120         # ... and bright
    red_height_m: float = 0.0
    red_width_m: float = 0.0
    fx_px: float = 0.0
    fy_px: float = 0.0           # 0 = same as fx (square pixels)
    min_distance_m: float = 0.15
    max_distance_m: float = 4.0
    size_tolerance: float = 0.30  # allowed relative disagreement of the two distance estimates
    min_taper: float = 0.0        # top width / bottom width; 0 disables. A tapered cup is ~1.3-1.5
    reject_truncated: bool = True  # box touching the frame edge has unreliable size

    def __post_init__(self):
        if self.enabled:
            for name in ("red_height_m", "red_width_m", "fx_px"):
                if getattr(self, name) <= 0:
                    raise ValueError(f"object_model.{name} must be measured (> 0) when enabled")
        if self.mode not in ("whole_cup", "red_region"):
            raise ValueError("object_model.mode must be whole_cup or red_region")
        if not 0 < self.min_distance_m < self.max_distance_m:
            raise ValueError("need 0 < min_distance_m < max_distance_m")
        if self.size_tolerance <= 0:
            raise ValueError("size_tolerance must be > 0")


@dataclass(frozen=True)
class TrackerConfig:
    confirm_hits: int = 3        # consecutive matched frames before "confirmed"
    max_misses: int = 5          # frames to coast before "lost"
    min_iou: float = 0.2         # association gate
    smoothing: float = 0.5       # EMA weight on the new measurement (1 = no smoothing)


@dataclass(frozen=True)
class TargetingConfig:
    # Crosshair position as a fraction of the frame. 0.5/0.5 = image centre.
    # If the gun is offset from the camera, set this to where the gun points
    # at the expected engagement range (measure it; do not guess).
    reticle_x: float = 0.5
    reticle_y: float = 0.5
    # Hit scan
    hit_margin: float = 0.15       # shrink the box this much per side before testing the crosshair
    hit_dwell_frames: int = 3      # consecutive on-target confirmed frames before a hit
    hit_cooldown_s: float = 1.0    # minimum time between hits
    # Follow controller (normalised outputs, -1..1). Gains are untuned guesses.
    kp_turn: float = 1.2
    turn_deadband: float = 0.05
    max_turn: float = 0.6
    follow_height_fraction: float = 0.35   # target box height / frame height at the desired distance
    range_deadband: float = 0.04
    kp_forward: float = 0.8
    max_forward: float = 0.5
    max_reverse: float = 0.3
    turn_first_threshold: float = 0.4      # |aim_x| above this: turn in place, no forward

    def __post_init__(self):
        if not (0 <= self.reticle_x <= 1 and 0 <= self.reticle_y <= 1):
            raise ValueError("reticle_x/y are fractions 0..1")
        if not 0 <= self.hit_margin < 0.5:
            raise ValueError("hit_margin must be 0..0.5")
        if self.hit_dwell_frames < 1 or self.hit_cooldown_s < 0:
            raise ValueError("hit_dwell_frames >= 1 and hit_cooldown_s >= 0")
        if not 0 < self.follow_height_fraction <= 1:
            raise ValueError("follow_height_fraction must be 0..1")


@dataclass(frozen=True)
class VisionConfig:
    color: ColorConfig = field(default_factory=ColorConfig)
    shape: ShapeConfig = field(default_factory=ShapeConfig)
    tracker: TrackerConfig = field(default_factory=TrackerConfig)
    object_model: ObjectModelConfig = field(default_factory=ObjectModelConfig)
    targeting: TargetingConfig = field(default_factory=TargetingConfig)

    @classmethod
    def from_dict(cls, data: dict) -> "VisionConfig":
        parts = {}
        for f, typ in (("color", ColorConfig), ("shape", ShapeConfig), ("tracker", TrackerConfig),
                         ("object_model", ObjectModelConfig), ("targeting", TargetingConfig)):
            section = data.get(f, {})
            known = {x.name for x in fields(typ)}
            unknown = set(section) - known
            if unknown:
                raise ValueError(f"unknown {f} keys: {sorted(unknown)}")
            parts[f] = typ(**section)
        unknown_sections = set(data) - {"color", "shape", "tracker", "object_model", "targeting", "comment"}
        if unknown_sections:
            raise ValueError(f"unknown config sections: {sorted(unknown_sections)}")
        return cls(**parts)

    @classmethod
    def load(cls, path: str | Path) -> "VisionConfig":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))

    def to_dict(self) -> dict:
        return asdict(self)
