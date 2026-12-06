"""Autonomous AI: roam the arena, avoid walls, find the red tank, chase it, shoot.

Inputs each control tick (20 Hz):
    follow        latest tank_vision FollowCommand (turn/forward -1..1,
                  mode tracking|holding|stopped, aim_x) or None
    vision_age_s  how old it is
    env           latest ObstacleReport from the camera (free space left /
                  centre / right, motion), or None if not available
Output: (forward, turn, state, reason), same as before, so the phone app and
mode manager need no changes. `self.fire_request` says the AI wants to pull
the trigger this tick; the control loop asks game.py, which decides HIT
(target really under the crosshair) or MISS.

States
    WAIT    no fresh camera frames -> stand still
    TRACK   enemy confirmed -> steer and keep distance with the follow
            controller (never driving forward into a blocked path); fire
            when the enemy is close to the crosshair
    HOLD    enemy briefly lost -> stand still for lost_grace_s
    SEARCH  spin in short bursts (pause to look), starting toward where the
            enemy was last seen (memory). After one sweep: ROAM if the camera
            can judge free space, otherwise sweep the other way.
    ROAM    drive forward slowly, steering toward the side with more open
            floor; keep watching for the enemy; SEARCH again after roam_s
    AVOID   floor ahead is blocked -> turn in place toward the open side
            until the way ahead is clear
    ESCAPE  driving but the view is not changing (pushing a wall) -> back up,
            then turn away; remember that heading as blocked

"Adaptive": ArenaMemory (arena_memory.py) remembers, per heading sector,
where the enemy was seen and where we got stuck. Search turns toward the
likeliest enemy sector and escapes turn toward sectors we have not been
blocked in. Memory fades over time because heading is dead-reckoned.

Nothing here is tuned on the real robot. All numbers live in AutonomyConfig and
can go in settings.json under "autonomy".
"""
from __future__ import annotations

from dataclasses import dataclass

from .arena_memory import ArenaMemory, MemoryConfig, wrap_deg

WAIT, TRACK, HOLD, SEARCH = "wait", "track", "hold", "search"
ROAM, AVOID, ESCAPE = "roam", "avoid", "escape"
STATES = (WAIT, TRACK, HOLD, SEARCH, ROAM, AVOID, ESCAPE)


@dataclass
class AutonomyConfig:
    vision_stale_s: float = 0.5      # older vision than this -> WAIT
    lost_grace_s: float = 1.0        # lost this long -> start SEARCH
    # search (spin and look)
    search_turn: float = 0.6         # turn rate while searching (normalised)
    search_burst_s: float = 0.35     # rotate this long...
    search_pause_s: float = 0.3      # ...then stop this long to look (sharp frames)
    search_sweep_deg: float = 360.0  # one sweep = this much turning (dead-reckoned, see turn_rate_dps)
    search_flip_after: int = 30      # ...or at most this many bursts
    # roam (explore)
    roam_enabled: bool = True        # needs the camera free-space sensing
    roam_speed: float = 0.7
    roam_steer: float = 0.8          # steer gain toward the freer side
    roam_s: float = 8.0              # roam this long, then spin-search again
    # walls / obstacles (free = fraction of floor visible ahead, 0..1)
    block_free: float = 0.30         # centre below this -> AVOID
    clear_free: float = 0.50         # AVOID ends when centre is above this
    avoid_turn: float = 0.5
    avoid_max_s: float = 2.5         # turned this long without clearing -> ESCAPE
    env_stale_s: float = 0.5
    # stuck / escape
    stuck_motion: float = 1.5        # mean grey change below this while driving = not moving
    stuck_after_s: float = 0.8
    stuck_min_forward: float = 0.15
    escape_reverse: float = 0.5
    escape_back_s: float = 1.0
    escape_turn_deg: float = 100.0   # then turn this much (dead-reckoned)...
    escape_turn_max_s: float = 2.5   # ...or for at most this long
    reorient_max_s: float = 3.0      # after a sweep, turn to a new direction for at most this long
    # shooting
    fire_aim_x: float = 0.12         # fire when |aim_x| is this small (shots can miss!)
    # adaptive memory
    adaptive: bool = True
    turn_rate_dps: float = 90.0      # degrees/second at turn=1 with your usual speed slider. MEASURE
    half_fov_deg: float = 31.0
    memory_decay_per_s: float = 0.03

    def memory_config(self) -> MemoryConfig:
        return MemoryConfig(enabled=self.adaptive, turn_rate_dps=self.turn_rate_dps,
                            half_fov_deg=self.half_fov_deg, decay_per_s=self.memory_decay_per_s)


class Autonomy:
    def __init__(self, cfg: AutonomyConfig | None = None):
        self.cfg = cfg or AutonomyConfig()
        self.memory = ArenaMemory(self.cfg.memory_config())
        self.state = WAIT
        self.fire_request = False
        self._lost_since: float | None = None
        self._last_side = 1.0          # +1 = target last seen to the right
        self._search_started: float | None = None
        self._bursts_done = 0
        self._search_dir = 1.0
        self._sweep_from = 0.0
        self._escape_turn_from = None
        self._reorient: tuple[float, float] | None = None   # (target heading, started)
        self._last_roam_heading: float | None = None
        self._phase_started: float | None = None   # ROAM / AVOID / ESCAPE start time
        self._turn_dir = 1.0
        self._driving_since: float | None = None
        self.last_env = None
        self.camera_offset_deg = 0.0   # set by the control loop when the camera is on a turned turret

    def reset(self):
        self.__init__(self.cfg)

    # ----- helpers -----
    def _out(self, now, f, t, state, reason):
        if state != self.state and state in (ROAM, AVOID, ESCAPE):
            self._phase_started = now
        self.state = state
        self.memory.step(now, t)
        self._note_driving(now, f)
        return f, t, state, reason

    def _note_driving(self, now, f):
        if abs(f) >= self.cfg.stuck_min_forward and f > 0:
            if self._driving_since is None:
                self._driving_since = now
        else:
            self._driving_since = None

    def _stuck(self, now, env) -> bool:
        c = self.cfg
        return (env is not None and env.motion is not None and self._driving_since is not None
                and now - self._driving_since >= c.stuck_after_s and env.motion < c.stuck_motion)

    def _start_escape(self, now, env):
        self.memory.hit_wall()
        self._escape_turn_from = None
        default = env.freest_side if env is not None else -self._last_side
        self._turn_dir = self.memory.prefer_turn(default)
        self._driving_since = None
        self.state = ESCAPE
        self._phase_started = now

    def _start_search(self, now):
        self._reorient = None
        self._search_started = now
        self._bursts_done = 0
        self._sweep_from = self.memory.total_turn
        self._search_dir = self.memory.prefer_turn(self._last_side)

    # ----- main -----
    def update(self, now: float, follow, vision_age_s: float | None, env=None,
               env_age_s: float | None = None):
        c = self.cfg
        self.fire_request = False
        if env is not None and env_age_s is not None and env_age_s > c.env_stale_s:
            env = None
        self.last_env = env
        if follow is None or vision_age_s is None or vision_age_s > c.vision_stale_s:
            self._search_started = None
            return self._out(now, 0.0, 0.0, WAIT, "waiting for camera")

        # Getting un-stuck takes priority over everything, even chasing.
        if self.state == ESCAPE:
            r = self._escape(now)
            if r is not None:
                if follow.mode == "tracking" and follow.aim_x is not None:
                    self.fire_request = abs(follow.aim_x) <= c.fire_aim_x   # still shoot if it lines up
                return r
        if self._stuck(now, env):
            self._start_escape(now, env)
            return self._escape(now)

        if follow.mode == "tracking":
            self._lost_since = None
            self._search_started = None
            if follow.aim_x is not None:
                self.memory.saw_enemy(follow.aim_x, self.camera_offset_deg)
                if abs(follow.aim_x) > 0.05:
                    self._last_side = 1.0 if follow.aim_x > 0 else -1.0
                self.fire_request = abs(follow.aim_x) <= c.fire_aim_x
            fwd, why = follow.forward, "firing" if self.fire_request else "aiming"
            if fwd > 0 and env is not None and env.centre < c.block_free:
                fwd, why = 0.0, why + ", blocked ahead"   # keep aiming, don't ram walls/boxes
            return self._out(now, fwd, follow.turn, TRACK, "enemy in sight: " + why)

        # holding (coasting) or stopped (no track)
        if self._lost_since is None:
            self._lost_since = now
        if follow.mode == "holding" or now - self._lost_since < c.lost_grace_s:
            return self._out(now, 0.0, 0.0, HOLD, "target lost, holding")

        if self.state == AVOID:
            return self._avoid(now, env)
        if self.state == ROAM:
            return self._roam(now, env)
        return self._search(now, env)

    # ----- behaviours -----
    def _search(self, now, env):
        c = self.cfg
        if self._search_started is None or self.state not in (SEARCH,):
            self._start_search(now)
        period = c.search_burst_s + c.search_pause_s
        t = now - self._search_started
        burst_idx = int(t // period)
        swept = self.memory.total_turn - self._sweep_from
        if self._reorient is not None:
            target, started = self._reorient
            err = wrap_deg(target - self.memory.heading)
            if env is None or abs(err) < 15 or now - started > c.reorient_max_s:
                self._reorient = None
                self._search_started = None
                if env is not None:
                    return self._roam(now, env, fresh=True)
                self._start_search(now)
                return self._search(now, env)
            return self._out(now, 0.0, c.avoid_turn * (1.0 if err > 0 else -1.0), SEARCH,
                             "searching (new direction)")
        if burst_idx >= c.search_flip_after or (c.search_sweep_deg > 0 and swept >= c.search_sweep_deg):
            if c.roam_enabled and env is not None:
                self._reorient = (self.memory.pick_roam_heading(self._last_roam_heading), now)
                return self._search(now, env)
            # No free-space sensing: sweep the other way instead of driving blind.
            self._search_started = now
            self._sweep_from = self.memory.total_turn
            self._search_dir = -self._search_dir
            t, burst_idx = 0.0, 0
        self._bursts_done = burst_idx
        if (t % period) < c.search_burst_s:
            return self._out(now, 0.0, c.search_turn * self._search_dir, SEARCH, "searching (turning)")
        return self._out(now, 0.0, 0.0, SEARCH, "searching (looking)")

    def _roam(self, now, env, fresh=False):
        c = self.cfg
        if env is None:                      # lost free-space sensing: don't drive blind
            self.state = SEARCH
            self._search_started = None
            return self._search(now, None)
        if fresh or self.state != ROAM:
            self.state = None                # force _out to stamp the phase start
            self._last_roam_heading = self.memory.heading
        elif now - (self._phase_started or now) >= c.roam_s:
            self.state = SEARCH
            self._start_search(now)
            return self._search(now, env)
        if env.centre < c.block_free:
            self._turn_dir = self.memory.prefer_turn(env.freest_side) \
                if abs(env.balance) < 0.1 else env.freest_side
            self.state = None
            return self._out(now, 0.0, c.avoid_turn * self._turn_dir, AVOID, "wall ahead: turning away")
        steer = max(-0.6, min(0.6, c.roam_steer * env.balance))
        # slow down as space ahead shrinks
        speed = c.roam_speed * max(0.4, min(1.0, env.centre / max(c.clear_free, 1e-3)))
        return self._out(now, speed, steer, ROAM, "exploring")

    def _avoid(self, now, env):
        c = self.cfg
        if env is None:
            self.state = SEARCH
            self._search_started = None
            return self._search(now, None)
        if env.centre >= c.clear_free:
            self.state = None
            return self._out(now, c.roam_speed, 0.0, ROAM, "path clear: exploring")
        if now - (self._phase_started or now) > c.avoid_max_s:
            self._start_escape(now, env)
            return self._escape(now)
        return self._out(now, 0.0, c.avoid_turn * self._turn_dir, AVOID, "wall ahead: turning away")

    def _escape(self, now):
        c = self.cfg
        t = now - (self._phase_started or now)
        if t < c.escape_back_s:
            return self._out(now, -c.escape_reverse, 0.0, ESCAPE, "stuck: backing up")
        if self._escape_turn_from is None:
            self._escape_turn_from = self.memory.total_turn
        turned = self.memory.total_turn - self._escape_turn_from
        if turned < c.escape_turn_deg and t < c.escape_back_s + c.escape_turn_max_s:
            return self._out(now, 0.0, c.avoid_turn * self._turn_dir, ESCAPE, "stuck: turning away")
        self.state = None
        self._search_started = None
        return None   # fall through to normal behaviour this tick
