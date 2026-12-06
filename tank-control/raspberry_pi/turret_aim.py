"""Turret aiming for a camera mounted ON the turret (micro servos, pan + optional tilt).

With the camera on the turret, the crosshair is where the gun points, so the
AI aims by moving the turret: each frame the pan angle steps toward the
enemy's position in the picture. The hull then turns to bring the turret back
toward straight ahead, so the turret never sits on its end stop for long.

When there is no target, the turret slews back to centre. The camera wall
sensing assumes the camera looks straight ahead, so it is only trusted while
the turret is within `centred_tol_deg` of centre.

Angles are servo degrees, 90 = straight ahead. Whether a bigger angle turns
the turret right or left depends on how the servo is mounted: set
`pan_invert` if it turns the wrong way (FIRST_RUN step 12).
Nothing here has run on the real servos yet.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class TurretConfig:
    enabled: bool = False
    pan_centre: float = 90.0
    tilt_centre: float = 90.0
    pan_limits: tuple = (20.0, 160.0)    # keep in step with pico/config.py PAN_LIMITS
    tilt_limits: tuple = (60.0, 120.0)
    use_tilt: bool = False               # True if the turret also has a tilt servo
    pan_invert: bool = False             # bigger angle should turn the turret RIGHT; flip if not
    tilt_invert: bool = False            # bigger angle should tilt UP; flip if not
    half_fov_deg: float = 31.0           # camera half field of view, horizontal
    half_vfov_deg: float = 24.0          # vertical
    aim_gain: float = 0.5                # fraction of the angle error corrected per frame (0..1)
    aim_deadband: float = 0.03           # |aim_x| smaller than this: don't move the servo
    max_step_deg: float = 2.0            # most the pan moves per control tick (20 Hz). Bigger jumps
                                         # move the target so far between frames that the tracker loses it
    return_delay_s: float = 1.0          # target gone this long before the turret recentres
    return_dps: float = 60.0             # slew back to centre this fast when no target
    hull_gain: float = 1.0               # hull turn per (pan offset / half range)
    hull_max_turn: float = 0.6
    hull_deadband_deg: float = 8.0       # turret this close to centre: hull doesn't turn
    centred_tol_deg: float = 10.0        # wall sensing trusted only this close to centre


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class TurretAim:
    def __init__(self, cfg: TurretConfig | None = None):
        self.cfg = cfg or TurretConfig()
        self.pan = self.cfg.pan_centre
        self.tilt = self.cfg.tilt_centre
        self._t: float | None = None
        self._seen_t: float | None = None

    # +offset = turret pointing right of the hull (in degrees), whatever the servo direction
    @property
    def offset_deg(self) -> float:
        d = self.pan - self.cfg.pan_centre
        return -d if self.cfg.pan_invert else d

    def centred(self) -> bool:
        return abs(self.offset_deg) <= self.cfg.centred_tol_deg

    def reset(self):
        self.__init__(self.cfg)

    def update(self, now: float, follow) -> float | None:
        """Move the turret for this tick. Returns the hull turn (-1..1) to use
        while tracking, or None when not tracking (keep the AI's own turn)."""
        c = self.cfg
        dt = 0.05 if self._t is None else clamp(now - self._t, 0.0, 0.5)
        self._t = now
        tracking = follow is not None and follow.mode == "tracking" and follow.aim_x is not None
        if tracking:
            self._seen_t = now
        if follow is not None and follow.mode == "holding":
            return 0.0                                  # target flickered: hold the aim
        if not tracking and self._seen_t is not None and now - self._seen_t < c.return_delay_s:
            return None                                 # just lost: keep pointing there a moment
        if not tracking:
            step = c.return_dps * dt
            self.pan += clamp(c.pan_centre - self.pan, -step, step)
            self.tilt += clamp(c.tilt_centre - self.tilt, -step, step)
            return None
        # pan: aim_x +1 = target at the right edge of the picture
        if abs(follow.aim_x) > c.aim_deadband:
            err = follow.aim_x * c.half_fov_deg * c.aim_gain
            err = clamp(err, -c.max_step_deg, c.max_step_deg)
            self.pan += -err if c.pan_invert else err
        self.pan = clamp(self.pan, *c.pan_limits)
        if c.use_tilt and getattr(follow, "aim_y", None) is not None and abs(follow.aim_y) > c.aim_deadband:
            # aim_y +1 = target low in the picture -> tilt down
            err = clamp(-follow.aim_y * c.half_vfov_deg * c.aim_gain, -c.max_step_deg, c.max_step_deg)
            self.tilt += -err if c.tilt_invert else err
            self.tilt = clamp(self.tilt, *c.tilt_limits)
        off = self.offset_deg
        if abs(off) < c.hull_deadband_deg:
            return 0.0
        half_range = max(1.0, (c.pan_limits[1] - c.pan_limits[0]) / 2)
        return clamp(c.hull_gain * off / half_range * 2, -c.hull_max_turn, c.hull_max_turn)

    def command(self) -> tuple[int, int]:
        """Servo angles to send to the Pico (T <pan> <tilt>)."""
        return int(round(self.pan)), int(round(self.tilt))
