"""Turret aiming logic (camera on a pan servo). No servos needed."""
from dataclasses import dataclass

from raspberry_pi.turret_aim import TurretAim, TurretConfig
from sim.arena_sim import SimConfig, run_match, summarise


@dataclass
class Follow:
    mode: str = "tracking"
    aim_x: float = None
    aim_y: float = None
    turn: float = 0.0
    forward: float = 0.0


def test_target_on_right_pans_right_then_hull_follows():
    t = TurretAim(TurretConfig(enabled=True))
    hull = None
    for k in range(20):
        hull = t.update(k * 0.05, Follow(aim_x=0.6))
    assert t.offset_deg > 20
    assert hull > 0                       # hull turns right to bring the turret back to centre


def test_small_error_is_ignored_and_steps_are_limited():
    t = TurretAim(TurretConfig(enabled=True, max_step_deg=2))
    t.update(0, Follow(aim_x=0.01))
    assert t.offset_deg == 0
    t.update(0.05, Follow(aim_x=1.0))
    assert t.offset_deg == 2


def test_invert_flips_servo_direction_but_not_offset():
    t = TurretAim(TurretConfig(enabled=True, pan_invert=True))
    t.update(0, Follow(aim_x=0.6))
    assert t.pan < 90 and t.offset_deg > 0


def test_holds_aim_briefly_then_recentres():
    t = TurretAim(TurretConfig(enabled=True, return_delay_s=1.0))
    for k in range(10):
        t.update(k * 0.05, Follow(aim_x=0.8))
    aimed = t.offset_deg
    assert t.update(0.6, Follow(mode="stopped")) is None and t.offset_deg == aimed
    for k in range(40):
        t.update(1.6 + k * 0.05, Follow(mode="stopped"))
    assert t.centred() and abs(t.offset_deg) < 1


def test_limits_respected():
    t = TurretAim(TurretConfig(enabled=True, pan_limits=(60, 120)))
    for k in range(100):
        t.update(k * 0.05, Follow(aim_x=1.0))
    assert t.pan == 120


def test_tilt_only_moves_when_enabled():
    t = TurretAim(TurretConfig(enabled=True))
    t.update(0, Follow(aim_x=0.0, aim_y=0.8))
    assert t.tilt == 90


def test_turret_ai_hits_in_simulation():
    s = summarise([run_match(seed, SimConfig(turret=True, match_s=45)) for seed in range(4)])
    assert s["matches_with_hit"] >= 0.75 and s["stuck_over_3s_per_match"] <= 0.5
