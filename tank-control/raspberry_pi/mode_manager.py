"""Chooses who drives: the phone (MANUAL), the robot itself (AUTO), each track
directly from the phone's Test tab (TEST), or nobody (STOP).

Rules
- STOP always wins and is latched: only an explicit MANUAL or AUTO leaves it.
- TEST drives the left and right tracks directly from two phone sliders, with
  the same timeout as MANUAL. For bench checks: which way each track turns,
  the slowest speed that moves it, whether both sides match.
- MANUAL uses the phone joystick; if joystick updates stop for
  manual_timeout_s (phone locked, Wi-Fi dropped), the tank stops.
- AUTO uses the autonomy command. If require_phone_in_auto is True, AUTO also
  stops when the phone page has been silent for phone_link_timeout_s (a
  dead-man switch). Off by default so the tank can run with no phone at all.
"""
from __future__ import annotations

from dataclasses import dataclass
import threading

MANUAL, AUTO, STOP, TEST = "manual", "auto", "stop", "test"
MODES = (MANUAL, AUTO, STOP, TEST)


@dataclass
class Decision:
    forward: float
    turn: float
    speed_scale: float
    source: str      # manual | auto | stop | test
    reason: str
    wheels: tuple[float, float] | None = None   # TEST: direct left/right instead of forward/turn


class ModeManager:
    def __init__(self, start_mode: str = STOP, manual_timeout_s: float = 0.5,
                 require_phone_in_auto: bool = False, phone_link_timeout_s: float = 2.0):
        if start_mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        self.mode = start_mode
        self.manual_timeout_s = manual_timeout_s
        self.require_phone_in_auto = require_phone_in_auto
        self.phone_link_timeout_s = phone_link_timeout_s
        self._lock = threading.Lock()
        self._joy = (0.0, 0.0)
        self._joy_t: float | None = None
        self._raw = (0.0, 0.0)
        self._raw_t: float | None = None
        self._phone_t: float | None = None
        self.speed_scale = 0.6

    # --- inputs (called from the web server thread) ---
    def set_mode(self, mode: str, now: float):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        with self._lock:
            self.mode = mode
            self._joy, self._joy_t = (0.0, 0.0), None   # never resume an old stick position
            self._raw, self._raw_t = (0.0, 0.0), None
            self._phone_t = now

    def joystick(self, forward: float, turn: float, now: float, speed_scale: float | None = None):
        with self._lock:
            self._joy = (max(-1.0, min(1.0, float(forward))), max(-1.0, min(1.0, float(turn))))
            self._joy_t = self._phone_t = now
            if speed_scale is not None:
                self.speed_scale = max(0.0, min(1.0, float(speed_scale)))

    def raw(self, left: float, right: float, now: float, speed_scale: float | None = None):
        with self._lock:
            self._raw = (max(-1.0, min(1.0, float(left))), max(-1.0, min(1.0, float(right))))
            self._raw_t = self._phone_t = now
            if speed_scale is not None:
                self.speed_scale = max(0.0, min(1.0, float(speed_scale)))

    def heartbeat(self, now: float):
        with self._lock:
            self._phone_t = now

    def phone_age(self, now: float) -> float | None:
        return None if self._phone_t is None else now - self._phone_t

    # --- output (called from the control loop) ---
    def decide(self, now: float, auto_forward: float, auto_turn: float, auto_reason: str) -> Decision:
        with self._lock:
            mode, joy, joy_t, phone_t, k = self.mode, self._joy, self._joy_t, self._phone_t, self.speed_scale
            raw, raw_t = self._raw, self._raw_t
        if mode == STOP:
            return Decision(0.0, 0.0, k, STOP, "stopped (drive or turn AI on)")
        if mode == TEST:
            if raw_t is None or now - raw_t > self.manual_timeout_s:
                return Decision(0.0, 0.0, k, TEST, "test: no slider input", (0.0, 0.0))
            return Decision(0.0, 0.0, k, TEST, "test: direct track control", raw)
        if mode == MANUAL:
            if joy_t is None or now - joy_t > self.manual_timeout_s:
                return Decision(0.0, 0.0, k, MANUAL, "no joystick input")
            return Decision(joy[0], joy[1], k, MANUAL, "phone")
        if self.require_phone_in_auto and (phone_t is None or now - phone_t > self.phone_link_timeout_s):
            return Decision(0.0, 0.0, k, AUTO, "phone link lost (dead-man)")
        # Autonomy has its own speed limits; the phone slider still caps it.
        return Decision(auto_forward, auto_turn, k, AUTO, auto_reason)
