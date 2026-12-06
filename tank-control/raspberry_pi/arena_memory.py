"""The "adaptive" part of the autonomy: a short-term memory of the arena.

There is no compass or wheel encoder, so heading is DEAD RECKONED from the
turn commands we send (turn command x turn_rate_dps x time). It drifts, which
is why the memory fades (`decay_per_s`) instead of being trusted forever.
Measure turn_rate_dps once on the real tank (spin at full turn for 5 s and
count degrees); until then it is a guess.

The memory keeps, per heading sector (12 x 30 degrees):
- where the enemy has been seen (more recent sightings count more), and
- where we have hit walls or got stuck.

The autonomy then:
- starts each search spin toward the sector the enemy was last seen in, and
- after escaping a wall, prefers to turn toward open sectors it has not been
  blocked in.

This is online adaptation during a match, not trained machine learning.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class MemoryConfig:
    enabled: bool = True
    sectors: int = 12
    turn_rate_dps: float = 90.0    # degrees per second at turn=+1 (MEASURE on the real tank)
    half_fov_deg: float = 31.0     # Pi Camera v2 is ~62 deg wide; v3 ~66 deg
    decay_per_s: float = 0.03      # every second, memories fade by this fraction
    block_weight: float = 0.6      # how much a wall/stuck event counts against a sector
    min_enemy_score: float = 0.2   # weaker than this: no idea where the enemy is


def wrap_deg(a: float) -> float:
    """-> -180..180"""
    return (a + 180.0) % 360.0 - 180.0


class ArenaMemory:
    def __init__(self, cfg: MemoryConfig | None = None):
        self.cfg = cfg or MemoryConfig()
        self.reset()

    def reset(self):
        n = self.cfg.sectors
        self.heading = 0.0                  # degrees, + = clockwise (right), 0 = where AUTO started
        self.total_turn = 0.0               # degrees turned either way since reset (for search sweeps)
        self.enemy = [0.0] * n
        self.blocked = [0.0] * n
        self._t: float | None = None

    # ----- sector helpers -----
    def _sector(self, heading_deg: float) -> int:
        n = self.cfg.sectors
        return int(((heading_deg % 360.0) / 360.0) * n) % n

    def _sector_centre(self, i: int) -> float:
        return wrap_deg((i + 0.5) * 360.0 / self.cfg.sectors)

    # ----- updates -----
    def step(self, now: float, turn_cmd: float):
        """Call every control tick with the turn we are commanding."""
        if self._t is not None:
            dt = max(0.0, min(0.5, now - self._t))
            delta = turn_cmd * self.cfg.turn_rate_dps * dt
            self.heading = wrap_deg(self.heading + delta)
            self.total_turn += abs(delta)
            k = max(0.0, 1.0 - self.cfg.decay_per_s * dt)
            self.enemy = [v * k for v in self.enemy]
            self.blocked = [v * k for v in self.blocked]
        self._t = now

    def saw_enemy(self, aim_x: float | None, camera_offset_deg: float = 0.0):
        """aim_x: -1..1 across the image (from the follow controller).
        camera_offset_deg: camera pointing this far right of the hull (turret)."""
        if not self.cfg.enabled:
            return
        off = camera_offset_deg + (aim_x or 0.0) * self.cfg.half_fov_deg
        i = self._sector(self.heading + off)
        self.enemy[i] = min(5.0, self.enemy[i] + 0.2)

    def hit_wall(self):
        if not self.cfg.enabled:
            return
        i = self._sector(self.heading)
        self.blocked[i] = min(5.0, self.blocked[i] + 1.0)

    # ----- decisions -----
    def enemy_bearing(self) -> float | None:
        """Relative bearing (deg, + = right) to the likeliest enemy sector, or None."""
        if not self.cfg.enabled:
            return None
        best = max(range(len(self.enemy)), key=lambda i: self.enemy[i])
        if self.enemy[best] < self.cfg.min_enemy_score:
            return None
        return wrap_deg(self._sector_centre(best) - self.heading)

    def openness(self, rel_deg: float) -> float:
        """Lower = we have been blocked around that relative direction."""
        i = self._sector(self.heading + rel_deg)
        return -self.cfg.block_weight * self.blocked[i]

    def pick_roam_heading(self, avoid_heading: float | None = None) -> float:
        """Absolute heading to explore next: the least-blocked sector, steering
        away from where we last roamed so we don't re-drive the same line."""
        best, best_score = self.heading, -math.inf
        for i in range(self.cfg.sectors):
            h = self._sector_centre(i)
            score = -self.cfg.block_weight * self.blocked[i] if self.cfg.enabled else 0.0
            if avoid_heading is not None:
                score -= 0.5 * (1 + math.cos(math.radians(h - avoid_heading)))   # 1 when same way
            # mild preference for not spinning too far
            score -= 0.1 * abs(wrap_deg(h - self.heading)) / 180.0
            if score > best_score:
                best, best_score = h, score
        return best

    def prefer_turn(self, default: float) -> float:
        """Pick a turn direction (+1 right / -1 left) for searching or escaping.

        Enemy memory wins; otherwise go toward the less-blocked side; ties keep
        `default`."""
        b = self.enemy_bearing()
        if b is not None and abs(b) > 5:
            return 1.0 if b > 0 else -1.0
        if not self.cfg.enabled:
            return default
        right = sum(self.openness(d) for d in (45, 90, 135))
        left = sum(self.openness(-d) for d in (45, 90, 135))
        if math.isclose(right, left, abs_tol=1e-6):
            return default
        return 1.0 if right > left else -1.0
