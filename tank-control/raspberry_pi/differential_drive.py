"""Differential (tank) drive mixing. Pure functions, no hardware.

Sign conventions:
    forward  +1 = full forward, -1 = full reverse
    turn     +1 = full RIGHT (clockwise seen from above). Same as
             tank_vision.targeting.FollowCommand.turn.
    ROS      geometry_msgs/Twist angular.z is + = LEFT (counter-clockwise), so
             twist_to_wheels() takes the ROS convention directly.
Wheel outputs are normalised -1..1 and become -1000..1000 Pico commands.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace


def clamp(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, v))


def _desaturate(left: float, right: float) -> tuple[float, float]:
    """Scale both sides down together so neither exceeds 1. Keeps the turn
    ratio (and so the path curvature) instead of clipping one side."""
    m = max(abs(left), abs(right), 1.0)
    return left / m, right / m


def mix(forward: float, turn: float) -> tuple[float, float]:
    """Arcade mix: joystick-style forward/turn -> (left, right), each -1..1."""
    forward, turn = clamp(forward), clamp(turn)
    return _desaturate(forward + turn, forward - turn)


def twist_to_wheels(linear_mps: float, angular_radps: float, track_width_m: float,
                    max_wheel_mps: float) -> tuple[float, float]:
    """ROS-style Twist (linear.x, angular.z with + = left) -> normalised wheels."""
    if track_width_m <= 0 or max_wheel_mps <= 0:
        raise ValueError("track_width_m and max_wheel_mps must be > 0")
    half = angular_radps * track_width_m / 2.0
    left = (linear_mps - half) / max_wheel_mps
    right = (linear_mps + half) / max_wheel_mps
    return _desaturate(left, right)


@dataclass
class DriveConfig:
    max_speed: float = 0.8       # overall cap, 0..1 (phone speed slider multiplies this)
    turn_scale: float = 0.7      # tank turns are fast; soften turning
    left_trim: float = 1.0       # if it drifts right, lower left_trim a little (e.g. 0.95)
    right_trim: float = 1.0
    deadband: float = 0.03       # |value| below this -> 0 (joystick noise)
    left_invert: bool = False    # flip a track from the phone app instead of rewiring/reflashing
    right_invert: bool = False
    swap_sides: bool = False     # left and right motors are plugged in the other way round
    cmd_max: int = 1000

    def __post_init__(self):
        if not 0 <= self.max_speed <= 1:
            raise ValueError("max_speed must be 0..1")
        if not 0 <= self.turn_scale <= 1:
            raise ValueError("turn_scale must be 0..1")
        if not (0 < self.left_trim <= 1 and 0 < self.right_trim <= 1):
            raise ValueError("trims must be in (0, 1]")
        if not 0 <= self.deadband < 0.5:
            raise ValueError("deadband must be 0..0.5")

    # Fields the phone app may change at run time (cmd_max is protocol, not a setting).
    EDITABLE = ("max_speed", "turn_scale", "left_trim", "right_trim", "deadband",
                "left_invert", "right_invert", "swap_sides")

    def updated(self, changes: dict) -> "DriveConfig":
        """New validated config with `changes` applied; unknown keys are an error."""
        bad = set(changes) - set(self.EDITABLE)
        if bad:
            raise ValueError(f"unknown setting(s): {', '.join(sorted(bad))}")
        types = {f.name: f.type for f in fields(self)}
        clean = {}
        for k, v in changes.items():
            if types[k] in (bool, "bool"):
                if not isinstance(v, bool):
                    raise ValueError(f"{k} must be true/false")
                clean[k] = v
            else:
                if isinstance(v, bool):
                    raise ValueError(f"{k} must be a number")
                clean[k] = float(v)
        return replace(self, **clean)

    def to_dict(self) -> dict:
        d = asdict(self)
        d.pop("cmd_max")
        return d


class DifferentialDrive:
    def __init__(self, cfg: DriveConfig | None = None):
        self.cfg = cfg or DriveConfig()

    def _finish(self, left: float, right: float, speed_scale: float) -> tuple[float, float]:
        """Speed cap, trims, deadband, then wiring fixes (invert/swap)."""
        c = self.cfg
        k = c.max_speed * clamp(speed_scale, 0.0, 1.0)
        left, right = clamp(left) * k * c.left_trim, clamp(right) * k * c.right_trim
        left = 0.0 if abs(left) < c.deadband else left
        right = 0.0 if abs(right) < c.deadband else right
        if c.left_invert:
            left = -left
        if c.right_invert:
            right = -right
        if c.swap_sides:
            left, right = right, left
        return left, right

    def wheels(self, forward: float, turn: float, speed_scale: float = 1.0) -> tuple[float, float]:
        left, right = mix(forward, turn * self.cfg.turn_scale)
        return self._finish(left, right, speed_scale)

    def _ints(self, lr: tuple[float, float]) -> tuple[int, int]:
        n = self.cfg.cmd_max
        return int(round(lr[0] * n)), int(round(lr[1] * n))

    def command(self, forward: float, turn: float, speed_scale: float = 1.0) -> tuple[int, int]:
        """-> (left, right) integers for the Pico 'M' command."""
        return self._ints(self.wheels(forward, turn, speed_scale))

    def raw_command(self, left: float, right: float, speed_scale: float = 1.0) -> tuple[int, int]:
        """Test mode: drive each track directly (no mixing), same caps and fixes."""
        return self._ints(self._finish(left, right, speed_scale))
