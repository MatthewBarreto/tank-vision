"""Autonomous behaviour: search for the red target, follow it, hold when unsure.

Input each control tick: the latest vision follow request (tank_vision
FollowCommand: turn/forward in -1..1, mode tracking|holding|stopped) and how
old it is. Output: (forward, turn, state, reason).

States
    WAIT     vision not running or frames stale -> stand still
    TRACK    confirmed target -> use the vision follow request
    HOLD     target briefly lost (tracker coasting, or lost < lost_grace_s) -> stand still
    SEARCH   no target for lost_grace_s -> rotate in place in short bursts,
             first toward the side the target was last seen, pausing between
             bursts so the camera gets sharp frames

There is no obstacle sensor in the hardware list, so autonomy cannot see walls;
it only turns in place while searching and only drives toward a confirmed
target, at the follow controller's capped speeds.
"""
from __future__ import annotations

from dataclasses import dataclass

WAIT, TRACK, HOLD, SEARCH = "wait", "track", "hold", "search"


@dataclass
class AutonomyConfig:
    vision_stale_s: float = 0.5      # older vision than this -> WAIT
    lost_grace_s: float = 1.0        # lost this long -> start SEARCH
    search_turn: float = 0.45        # turn rate while searching (normalised)
    search_burst_s: float = 0.35     # rotate this long...
    search_pause_s: float = 0.45     # ...then stop this long to look
    search_flip_after: int = 12      # bursts before reversing direction (~a full turn; tune)


class Autonomy:
    def __init__(self, cfg: AutonomyConfig | None = None):
        self.cfg = cfg or AutonomyConfig()
        self.state = WAIT
        self._lost_since: float | None = None
        self._last_side = 1.0          # +1 = target last seen to the right
        self._search_started: float | None = None
        self._bursts_done = 0
        self._search_dir = 1.0

    def reset(self):
        self.__init__(self.cfg)

    def update(self, now: float, follow, vision_age_s: float | None):
        c = self.cfg
        if follow is None or vision_age_s is None or vision_age_s > c.vision_stale_s:
            self.state = WAIT
            self._search_started = None
            return 0.0, 0.0, WAIT, "waiting for camera"

        if follow.mode == "tracking":
            self.state = TRACK
            self._lost_since = None
            self._search_started = None
            if follow.aim_x is not None and abs(follow.aim_x) > 0.05:
                self._last_side = 1.0 if follow.aim_x > 0 else -1.0
            return follow.forward, follow.turn, TRACK, "following target"

        # holding (coasting) or stopped (no track)
        if self._lost_since is None:
            self._lost_since = now
        if follow.mode == "holding" or now - self._lost_since < c.lost_grace_s:
            self.state = HOLD
            return 0.0, 0.0, HOLD, "target lost, holding"

        if self._search_started is None:
            self._search_started = now
            self._bursts_done = 0
            self._search_dir = self._last_side
        period = c.search_burst_s + c.search_pause_s
        t = now - self._search_started
        burst_idx = int(t // period)
        if burst_idx >= c.search_flip_after:
            # Swept one way long enough; sweep the other way.
            self._search_started = now
            self._search_dir = -self._search_dir
            t, burst_idx = 0.0, 0
        self._bursts_done = burst_idx
        self.state = SEARCH
        if (t % period) < c.search_burst_s:
            return 0.0, c.search_turn * self._search_dir, SEARCH, "searching (turning)"
        return 0.0, 0.0, SEARCH, "searching (looking)"
