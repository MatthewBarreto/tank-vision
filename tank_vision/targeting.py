"""Targeting (aim + follow) and hit scan for a red target such as the other tank.

Pure logic, no motors. FollowController produces NORMALISED requests
(turn and forward in -1..1). Converting them into motor commands belongs to the
controls owner (Dean's controller/Pico path), behind its own limits and stop
behaviour; nothing here drives hardware.

Hit scan is a game-style instant hit: no projectile. A hit registers when a
CONFIRMED track sits under the crosshair for `hit_dwell_frames` consecutive
frames, then a cooldown starts. Scoring/damage is the game owner's job; this
module only emits the hit event with the evidence behind it.
"""
from __future__ import annotations

from dataclasses import dataclass

from .config import TargetingConfig
from .tracker import TrackState


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def reticle_px(frame_size: tuple[int, int], cfg: TargetingConfig) -> tuple[float, float]:
    w, h = frame_size
    return cfg.reticle_x * w, cfg.reticle_y * h


def aim_error(box, frame_size: tuple[int, int], cfg: TargetingConfig) -> tuple[float, float]:
    """Target centre minus crosshair, normalised so the frame edges are about +-1.

    +x = target is right of the crosshair (turn right), +y = target is below.
    """
    w, h = frame_size
    rx, ry = reticle_px(frame_size, cfg)
    cx, cy = box[0] + box[2] / 2.0, box[1] + box[3] / 2.0
    return (cx - rx) / (w / 2.0), (cy - ry) / (h / 2.0)


def on_target(box, frame_size: tuple[int, int], cfg: TargetingConfig) -> bool:
    """Crosshair inside the target box shrunk by hit_margin on each side."""
    rx, ry = reticle_px(frame_size, cfg)
    mx, my = box[2] * cfg.hit_margin, box[3] * cfg.hit_margin
    return (box[0] + mx <= rx <= box[0] + box[2] - mx and
            box[1] + my <= ry <= box[1] + box[3] - my)


@dataclass
class FollowCommand:
    turn: float      # -1 (full left) .. +1 (full right)
    forward: float   # -1 (reverse) .. +1 (full forward)
    mode: str        # tracking | holding | stopped
    aim_x: float | None = None
    aim_y: float | None = None
    range_error: float | None = None


class FollowController:
    """Proportional steer-to-centre and keep-distance controller.

    Range proxy: the target's box height as a fraction of the frame height.
    Bigger than `follow_height_fraction` means too close (back off), smaller
    means too far (drive forward). This is uncalibrated; a real range needs the
    camera calibration and the target's measured height.
    """

    def __init__(self, cfg: TargetingConfig | None = None):
        self.cfg = cfg or TargetingConfig()

    def update(self, track: TrackState, frame_size: tuple[int, int]) -> FollowCommand:
        cfg = self.cfg
        if track.box is None or track.status not in ("confirmed", "coasting"):
            return FollowCommand(0.0, 0.0, "stopped")
        ax, ay = aim_error(track.box, frame_size, cfg)
        if track.status == "coasting":
            # Stale box: do not drive on old data. Hold still until re-acquired.
            return FollowCommand(0.0, 0.0, "holding", ax, ay)
        turn = 0.0 if abs(ax) < cfg.turn_deadband else clamp(cfg.kp_turn * ax, -cfg.max_turn, cfg.max_turn)
        height_frac = track.box[3] / frame_size[1]
        range_err = cfg.follow_height_fraction - height_frac   # + = too far
        fwd = 0.0 if abs(range_err) < cfg.range_deadband else clamp(
            cfg.kp_forward * range_err / cfg.follow_height_fraction, -cfg.max_reverse, cfg.max_forward)
        # Don't charge forward while badly off-axis; turn first.
        if abs(ax) > cfg.turn_first_threshold:
            fwd = min(fwd, 0.0)
        return FollowCommand(turn, fwd, "tracking", ax, ay, range_err)


@dataclass
class HitEvent:
    track_id: int
    time_s: float
    aim_x: float
    aim_y: float
    dwell_frames: int
    box: tuple


class HitScan:
    def __init__(self, cfg: TargetingConfig | None = None):
        self.cfg = cfg or TargetingConfig()
        self.dwell = 0
        self.last_hit_s: float | None = None
        self._track_id = None

    def cooling_down(self, now_s: float) -> bool:
        return self.last_hit_s is not None and now_s - self.last_hit_s < self.cfg.hit_cooldown_s

    def update(self, track: TrackState, frame_size: tuple[int, int], now_s: float) -> HitEvent | None:
        cfg = self.cfg
        if track.track_id != self._track_id:
            self.dwell, self._track_id = 0, track.track_id
        # Only a fresh, confirmed track can score: never tentative, never coasting.
        if track.status != "confirmed" or track.box is None or not on_target(track.box, frame_size, cfg):
            self.dwell = 0
            return None
        self.dwell += 1
        if self.dwell < cfg.hit_dwell_frames or self.cooling_down(now_s):
            return None
        self.last_hit_s = now_s
        ax, ay = aim_error(track.box, frame_size, cfg)
        event = HitEvent(track.track_id, now_s, ax, ay, self.dwell, tuple(float(v) for v in track.box))
        self.dwell = 0
        return event
