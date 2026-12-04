"""Single-target tracker with explicit states.

States:  searching -> tentative -> confirmed -> coasting -> lost/searching
- A detection must persist `confirm_hits` frames before it is reported as
  confirmed, which suppresses one-frame false positives.
- When a confirmed target is briefly missing it coasts (last box, flagged stale)
  for up to `max_misses` frames instead of flickering.
- Association uses IoU so a different red object elsewhere does not hijack
  the track; a non-overlapping detection starts a new tentative track only
  after the current one is lost.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import itertools

from .config import TrackerConfig

Box = tuple[float, float, float, float]  # x, y, w, h


def iou(a: Box, b: Box) -> float:
    ax2, ay2, bx2, by2 = a[0] + a[2], a[1] + a[3], b[0] + b[2], b[1] + b[3]
    iw = max(0.0, min(ax2, bx2) - max(a[0], b[0]))
    ih = max(0.0, min(ay2, by2) - max(a[1], b[1]))
    inter = iw * ih
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / union if union > 0 else 0.0


@dataclass
class TrackState:
    track_id: int | None = None
    status: str = "searching"   # searching | tentative | confirmed | coasting
    box: Box | None = None
    hits: int = 0
    misses: int = 0
    age: int = 0
    history: list[str] = field(default_factory=list)

    @property
    def reportable(self) -> bool:
        return self.status in ("confirmed", "coasting")


class Tracker:
    def __init__(self, config: TrackerConfig | None = None):
        self.config = config or TrackerConfig()
        self.state = TrackState()
        self._ids = itertools.count(1)

    def reset(self) -> None:
        self.state = TrackState()

    def update(self, box: Box | None) -> TrackState:
        cfg, s = self.config, self.state
        s.age += 1
        matched = box is not None and (s.box is None or iou(s.box, box) >= cfg.min_iou)

        if s.status == "searching":
            if box is not None:
                self._start(box)
        elif matched:
            a = cfg.smoothing
            s.box = tuple(a * n + (1 - a) * o for n, o in zip(box, s.box))
            s.hits += 1
            s.misses = 0
            if s.status == "tentative" and s.hits >= cfg.confirm_hits:
                s.status = "confirmed"
            elif s.status == "coasting":
                s.status = "confirmed"
        else:
            s.misses += 1
            if s.status == "tentative":
                # Unconfirmed tracks are dropped immediately; restart on new box.
                self.reset()
                if box is not None:
                    self._start(box)
            elif s.misses > cfg.max_misses:
                self.reset()
                if box is not None:
                    self._start(box)
            else:
                s.status = "coasting"
        self.state.history = (self.state.history + [self.state.status])[-50:]
        return self.state

    def _start(self, box: Box) -> None:
        self.state = TrackState(track_id=next(self._ids), status="tentative",
                                box=tuple(float(v) for v in box), hits=1)
        if self.config.confirm_hits <= 1:
            self.state.status = "confirmed"
