"""End-to-end check in the 2-D arena simulator (fake camera, perfect motors).

Shows the AI finds, chases and shoots a wandering enemy around walls and boxes
in simulation. It does not show the same on the real robot.
"""
from sim.arena_sim import SimConfig, run_match, summarise


def test_ai_finds_and_shoots_enemy_in_simulation():
    res = [run_match(seed, SimConfig(match_s=45)) for seed in range(4)]
    s = summarise(res)
    assert s["matches_with_hit"] >= 0.75
    assert 0.3 < s["accuracy"] < 1.0          # shots can miss
    assert s["stuck_over_3s_per_match"] <= 0.5
    assert s["blocked_pct"] < 10
