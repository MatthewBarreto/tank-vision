"""The autonomous AI's decisions, fed made-up vision and free-space readings.

Pure logic tests: no camera, no motors. They show the state machine does
what it is designed to do; real-robot behaviour still needs the arena.
"""
from dataclasses import dataclass

import pytest

from raspberry_pi.arena_memory import ArenaMemory, MemoryConfig
from raspberry_pi.autonomy import (AVOID, ESCAPE, ROAM, SEARCH, TRACK, Autonomy,
                                   AutonomyConfig)
from raspberry_pi.obstacles import ObstacleReport


@dataclass
class Follow:
    turn: float = 0.0
    forward: float = 0.0
    mode: str = "stopped"
    aim_x: float = None


NONE = Follow()
OPEN = ObstacleReport(1.0, 1.0, 1.0, motion=10.0)


def run(a, t0, t1, follow=NONE, env=OPEN, dt=0.05):
    out, t = None, t0
    while t < t1 - 1e-9:
        out = a.update(t, follow, 0.03, env, 0.03)
        t += dt
    return out


def quick(**kw):
    base = dict(lost_grace_s=0, search_sweep_deg=90, turn_rate_dps=90)
    base.update(kw)
    return Autonomy(AutonomyConfig(**base))


def test_searches_then_roams_when_floor_is_visible():
    a = quick()
    assert run(a, 0, 0.2)[2] == SEARCH
    f, t, s, _ = run(a, 0.2, 6.0)
    assert s == ROAM and f > 0


def test_no_free_space_info_never_drives_forward_without_target():
    a = quick()
    for k in range(400):
        f, _, s, _ = a.update(k * 0.05, NONE, 0.03, None, None)
        assert f == 0 and s == SEARCH


def test_roam_steers_toward_open_side():
    a = quick()
    run(a, 0, 6)
    f, t, s, _ = run(a, 6, 6.2, env=ObstacleReport(0.4, 0.9, 1.0, motion=10))
    assert s == ROAM and t > 0


def test_wall_ahead_turns_toward_open_side_then_carries_on():
    a = quick()
    run(a, 0, 6)
    f, t, s, _ = run(a, 6, 6.2, env=ObstacleReport(0.1, 0.1, 0.6, motion=10))
    assert s == AVOID and f == 0 and t > 0
    f, t, s, _ = run(a, 6.2, 6.4, env=OPEN)
    assert s == ROAM and f > 0


def test_pushing_a_wall_backs_up_then_turns():
    a = quick(stuck_after_s=0.5)
    run(a, 0, 6)
    still = ObstacleReport(1.0, 1.0, 1.0, motion=0.3)     # view not changing while driving
    f, t, s, _ = run(a, 6, 6.3, env=still)
    assert s == ESCAPE and f < 0
    f, t, s, _ = run(a, 6.3, 6.0 + a.cfg.escape_back_s + 0.3, env=OPEN)
    assert s == ESCAPE and f == 0 and t != 0
    assert max(a.memory.blocked) > 0                       # remembered that heading as blocked


def test_track_fires_only_near_crosshair():
    a = quick()
    a.update(0, Follow(0.0, 0.2, "tracking", aim_x=0.05), 0.03, OPEN, 0.03)
    assert a.state == TRACK and a.fire_request
    a.update(0.05, Follow(0.4, 0.0, "tracking", aim_x=0.4), 0.03, OPEN, 0.03)
    assert not a.fire_request


def test_track_does_not_drive_into_blocked_path():
    a = quick()
    f, t, s, _ = a.update(0, Follow(0.3, 0.4, "tracking", aim_x=0.3), 0.03,
                          ObstacleReport(1, 0.1, 1, motion=10), 0.03)
    assert s == TRACK and f == 0 and t == 0.3


def test_stale_free_space_is_ignored():
    a = quick()
    for k in range(200):
        f, _, _, _ = a.update(k * 0.05, NONE, 0.03, OPEN, env_age_s=2.0)
        assert f == 0


def test_memory_turns_search_toward_where_enemy_was_seen():
    m = ArenaMemory(MemoryConfig(turn_rate_dps=90))
    m.step(0, 0)
    m.saw_enemy(0.0)                  # enemy dead ahead at heading 0
    m.saw_enemy(0.0)
    for k in range(1, 21):            # then we turned right ~90 deg
        m.step(k * 0.05, 1.0)
    assert m.heading == pytest.approx(90, abs=5)
    assert m.prefer_turn(default=1.0) == -1.0      # so turn back left to find it


def test_memory_avoids_blocked_side_when_no_enemy_known():
    m = ArenaMemory(MemoryConfig())
    m.step(0, 0)
    m.heading = 90.0
    m.hit_wall()                      # blocked on our right (relative to heading 0)
    m.heading = 0.0
    assert m.prefer_turn(default=1.0) == -1.0


def test_memory_off_keeps_default():
    m = ArenaMemory(MemoryConfig(enabled=False))
    m.saw_enemy(0.5)
    assert m.prefer_turn(default=1.0) == 1.0 and m.enemy_bearing() is None


def test_memory_fades():
    m = ArenaMemory(MemoryConfig(decay_per_s=0.5))
    m.step(0, 0)
    m.saw_enemy(0.0)
    for k in range(1, 100):
        m.step(k * 0.05, 0)
    assert m.enemy_bearing() is None
