"""Write simulator matches to JSON for the animated replay page.

    python3 tank-control/sim/export_replay.py out.json --turret --seeds 3 7 5
"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim.arena_sim import SimConfig, run_match  # noqa: E402


def export(seeds, cfg, every=2):
    out = []
    for seed in seeds:
        trace = []
        r = run_match(seed, cfg, trace=trace)
        frames, pending = [], None
        for i, f in enumerate(trace):
            pending = f["shot"] or pending
            if i % every == 0:
                g = dict(f)
                g["shot"], pending = pending, None
                frames.append(g)
        reasons = sorted({f["r"] for f in frames})
        shot_code = {None: 0, "miss": 1, "hit": 2}
        see_code = {"stopped": 0, "holding": 1, "tracking": 2}
        rows = [[f["t"], f["x"], f["y"], f["th"], f["tur"], f["ex"], f["ey"], f["eth"],
                 reasons.index(f["r"]), shot_code[f["shot"]], see_code.get(f["see"], 0),
                 *(f["env"] if f["env"] else [-1, -1, -1])] for f in frames]
        out.append({"seed": seed, "arena": cfg.arena, "radius": cfg.robot_radius,
                    "boxes": [[round(v, 3) for v in (b.x0, b.y0, b.x1, b.y1)] for b in r.arena.boxes],
                    "hits": r.hits, "shots": r.shots, "first_hit": r.first_hit_s,
                    "columns": ["t", "x", "y", "th", "turret_deg", "ex", "ey", "eth", "reason",
                                "shot(0 none,1 miss,2 hit)", "sees(0 no,1 holding,2 tracking)",
                                "free_left", "free_centre", "free_right"],
                    "reasons": reasons, "frames": rows})
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out")
    p.add_argument("--seeds", type=int, nargs="+", default=[3, 7, 5])
    p.add_argument("--turret", action="store_true")
    p.add_argument("--seconds", type=float, default=60)
    a = p.parse_args()
    cfg = SimConfig(turret=a.turret, n_boxes=4, enemy_speed=0.08, match_s=a.seconds)
    Path(a.out).write_text(json.dumps(export(a.seeds, cfg), separators=(",", ":")))
