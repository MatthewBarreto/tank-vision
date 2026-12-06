"""2-D arena simulator for the autonomy AI (no robot, no camera needed).

What is REAL code here: Autonomy (the AI), DifferentialDrive (motor mixing),
tank_vision Tracker / FollowController / on_target (the same tracking, follow
and lock logic the Pi runs), and Game (hit / miss / reload).

What is FAKED: the camera. Instead of images, the simulator works out where
the red enemy would appear in a 62-degree camera view (with dropped frames and
pixel noise), how much open floor the camera would see ahead (ray casting to
walls and boxes), and how much the view changes (motion). The motors are
perfect, the floor is flat, and the arena size is a guess (2.4 m square).

So a good sim result means the decision logic is sound. It does NOT mean the
real camera will see walls this cleanly or that the real tank turns at the
speeds assumed here. Those need the real robot.

    python3 tank-control/sim/arena_sim.py                 # 20 matches, summary table
    python3 tank-control/sim/arena_sim.py --png run.png   # also draw one match
    python3 tank-control/sim/arena_sim.py --compare       # adaptive memory on vs off
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import random
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))          # raspberry_pi/
sys.path.insert(0, str(HERE.parent.parent))   # tank_vision/

from raspberry_pi.autonomy import Autonomy, AutonomyConfig  # noqa: E402
from raspberry_pi.differential_drive import DifferentialDrive, DriveConfig  # noqa: E402
from raspberry_pi.game import Game, GameConfig  # noqa: E402
from raspberry_pi.obstacles import ObstacleReport  # noqa: E402
from raspberry_pi.turret_aim import TurretAim, TurretConfig  # noqa: E402
from tank_vision.config import TargetingConfig, TrackerConfig  # noqa: E402
from tank_vision.targeting import FollowController, on_target  # noqa: E402
from tank_vision.tracker import Tracker  # noqa: E402

DT = 0.05                      # 20 Hz control loop, like run_tank.py
IMG_W, IMG_H = 640, 480
HALF_FOV = math.radians(31)
FOCAL = (IMG_W / 2) / math.tan(HALF_FOV)


@dataclass
class Rect:
    x0: float
    y0: float
    x1: float
    y1: float

    def contains_circle(self, x, y, r):
        cx, cy = min(max(x, self.x0), self.x1), min(max(y, self.y0), self.y1)
        return (x - cx) ** 2 + (y - cy) ** 2 < r * r


@dataclass
class SimConfig:
    arena: float = 2.4               # square arena side, metres (GUESS: measure the real one)
    n_boxes: int = 3                 # obstacles
    box_size: tuple = (0.25, 0.4)
    robot_radius: float = 0.10
    track_width: float = 0.15
    max_wheel_mps: float = 0.35      # GUESS: TT motor tank at full command
    enemy_speed: float = 0.10        # enemy wanders this fast (0 = parked)
    enemy_height: float = 0.12       # red part of the enemy seen by the camera, metres
    enemy_width: float = 0.18
    miss_rate: float = 0.10          # detector drops this fraction of frames
    px_noise: float = 4.0
    free_near: float = 0.12          # metres: floor visible from here (bottom of image)...
    free_far: float = 0.90           # ...to here (horizon band top). free = 0..1 between
    match_s: float = 90.0
    turret: bool = False             # camera + gun on a panning turret (micro servo, instant moves)


@dataclass
class Body:
    x: float
    y: float
    th: float                        # radians, 0 = +x, + = counter-clockwise
    path: list = field(default_factory=list)


class Arena:
    def __init__(self, cfg: SimConfig, rng: random.Random):
        self.cfg, self.rng = cfg, rng
        a = cfg.arena
        self.walls = [Rect(-1, -1, a + 1, 0), Rect(-1, a, a + 1, a + 1),
                      Rect(-1, -1, 0, a + 1), Rect(a, -1, a + 1, a + 1)]
        self.boxes: list[Rect] = []
        for _ in range(200):
            if len(self.boxes) >= cfg.n_boxes:
                break
            w, h = rng.uniform(*cfg.box_size), rng.uniform(*cfg.box_size)
            x, y = rng.uniform(0.4, a - 0.4 - w), rng.uniform(0.4, a - 0.4 - h)
            r = Rect(x, y, x + w, y + h)
            if all(not _overlap(r, b, 0.35) for b in self.boxes):
                self.boxes.append(r)

    @property
    def solids(self):
        return self.walls + self.boxes

    def free_spot(self, r):
        a = self.cfg.arena
        for _ in range(500):
            x, y = self.rng.uniform(r + 0.05, a - r - 0.05), self.rng.uniform(r + 0.05, a - r - 0.05)
            if not self.collides(x, y, r + 0.05):
                return x, y
        raise RuntimeError("no free spot")

    def collides(self, x, y, r, others=()):
        if any(s.contains_circle(x, y, r) for s in self.solids):
            return True
        return any((x - o.x) ** 2 + (y - o.y) ** 2 < (2 * r) ** 2 for o in others)

    def ray(self, x, y, ang, max_d=3.0, others=(), other_r=0.1):
        """Distance to the first solid along a ray (exact ray-box and ray-circle hits)."""
        dx, dy = math.cos(ang), math.sin(ang)
        best = max_d
        for s in self.solids:
            d = _ray_rect(x, y, dx, dy, s)
            if d is not None and d < best:
                best = d
        for o in others:
            d = _ray_circle(x, y, dx, dy, o.x, o.y, other_r)
            if d is not None and d < best:
                best = d
        return best


def _ray_rect(x, y, dx, dy, r: Rect):
    tmin, tmax = 0.0, math.inf
    for p, d, lo, hi in ((x, dx, r.x0, r.x1), (y, dy, r.y0, r.y1)):
        if abs(d) < 1e-12:
            if p < lo or p > hi:
                return None
            continue
        t1, t2 = (lo - p) / d, (hi - p) / d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax:
            return None
    return tmin


def _ray_circle(x, y, dx, dy, cx, cy, r):
    fx, fy = x - cx, y - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    if t < 0:
        t = -b + math.sqrt(disc)
    return t if t >= 0 else None


def _overlap(a: Rect, b: Rect, pad: float):
    return not (a.x1 + pad < b.x0 or b.x1 + pad < a.x0 or a.y1 + pad < b.y0 or b.y1 + pad < a.y0)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def move(arena: Arena, body: Body, left: float, right: float, cfg: SimConfig, others=()) -> bool:
    """Differential drive step. left/right -1..1. Returns False if blocked (no movement)."""
    vl, vr = left * cfg.max_wheel_mps, right * cfg.max_wheel_mps
    v, w = (vl + vr) / 2, (vr - vl) / cfg.track_width   # w + = counter-clockwise
    nth = _wrap(body.th + w * DT)
    nx, ny = body.x + v * math.cos(nth) * DT, body.y + v * math.sin(nth) * DT
    if arena.collides(nx, ny, cfg.robot_radius, others):
        # Tracks can still pivot in place against a wall.
        if not arena.collides(body.x, body.y, cfg.robot_radius * 0.98, others):
            body.th = nth
        return False
    body.x, body.y, body.th = nx, ny, nth
    return True


class FakeCamera:
    """Turns the sim world into what the Pi's vision pipeline would output."""

    def __init__(self, arena: Arena, cfg: SimConfig, rng: random.Random, tcfg: TargetingConfig):
        self.arena, self.cfg, self.rng, self.tcfg = arena, cfg, rng, tcfg
        self.tracker = Tracker(TrackerConfig())
        self.follow = FollowController(tcfg)
        self.on_frames = 0
        self._hist = []

    def enemy_box(self, me: Body, enemy: Body, cam_offset_deg: float = 0.0):
        dx, dy = enemy.x - me.x, enemy.y - me.y
        dist = math.hypot(dx, dy)
        cam_th = me.th - math.radians(cam_offset_deg)       # turret right = clockwise
        bearing = _wrap(math.atan2(dy, dx) - cam_th)         # + = left of centre
        if abs(bearing) > HALF_FOV * 0.98 or dist < 0.05:
            return None
        # line of sight: no box (or wall) in between
        if self.arena.ray(me.x, me.y, cam_th + bearing, max_d=dist) < dist - 0.12:
            return None
        if self.rng.random() < self.cfg.miss_rate:
            return None
        cx = IMG_W / 2 - FOCAL * math.tan(bearing) + self.rng.gauss(0, self.cfg.px_noise)
        h = min(IMG_H, FOCAL * self.cfg.enemy_height / dist)
        w = min(IMG_W, FOCAL * self.cfg.enemy_width / dist)
        cy = IMG_H / 2 + self.rng.gauss(0, self.cfg.px_noise)
        return (cx - w / 2, cy - h / 2, w, h)

    def frame(self, me: Body, enemy: Body, t: float, cam_offset_deg: float = 0.0):
        box = self.enemy_box(me, enemy, cam_offset_deg)
        track = self.tracker.update(box)
        cmd = self.follow.update(track, (IMG_W, IMG_H))
        on = track.status == "confirmed" and track.box is not None and on_target(track.box, (IMG_W, IMG_H), self.tcfg)
        self.on_frames = self.on_frames + 1 if on else 0
        locked = self.on_frames >= self.tcfg.hit_dwell_frames
        env = self.environment(me, enemy, t)
        return cmd, locked, env

    def environment(self, me: Body, enemy: Body, t: float) -> ObstacleReport:
        c = self.cfg
        zones = []
        for lo, hi in ((HALF_FOV, HALF_FOV / 3), (HALF_FOV / 3, -HALF_FOV / 3), (-HALF_FOV / 3, -HALF_FOV)):
            frees = []
            for k in range(5):
                ang = me.th + lo + (hi - lo) * (k + 0.5) / 5
                d = self.arena.ray(me.x, me.y, ang, max_d=c.free_far + 0.1, others=[enemy], other_r=c.robot_radius)
                d -= c.robot_radius
                frees.append(min(1.0, max(0.0, (d - c.free_near) / (c.free_far - c.free_near))))
            frees.sort()
            zones.append(frees[1])                        # ~25th percentile, like FloorSensor
        # motion: how much the view changed over ~0.25 s (grey levels, like MotionMeter)
        self._hist.append((t, me.x, me.y, me.th))
        while self._hist and t - self._hist[0][0] > 0.25:
            self._hist.pop(0)
        _, x0, y0, th0 = self._hist[0]
        moved = math.hypot(me.x - x0, me.y - y0) / 0.02 + abs(_wrap(me.th - th0)) / math.radians(5)
        motion = 0.6 + abs(self.rng.gauss(0, 0.3)) + 3.0 * moved
        return ObstacleReport(left=zones[0], centre=zones[1], right=zones[2], motion=motion)


@dataclass
class MatchResult:
    seed: int
    shots: int
    hits: int
    first_hit_s: float | None
    blocked_ticks: int
    long_stucks: int                 # times we stayed pinned > 3 s
    coverage: float                  # fraction of 20 cm cells visited
    states: dict
    me: Body
    enemy: Body
    arena: Arena

    @property
    def misses(self):
        return self.shots - self.hits


def run_match(seed: int, cfg: SimConfig | None = None, acfg: AutonomyConfig | None = None,
              tcfg: TargetingConfig | None = None, trace: list | None = None) -> MatchResult:
    """trace: pass a list to get one dict per tick (for replays)."""
    cfg = cfg or SimConfig()
    rng = random.Random(seed)
    arena = Arena(cfg, rng)
    me = Body(*arena.free_spot(cfg.robot_radius), rng.uniform(-math.pi, math.pi))
    enemy = Body(*arena.free_spot(cfg.robot_radius), rng.uniform(-math.pi, math.pi))
    for _ in range(200):           # start them apart
        if math.hypot(me.x - enemy.x, me.y - enemy.y) > cfg.arena * 0.45:
            break
        enemy.x, enemy.y = arena.free_spot(cfg.robot_radius)
    tcfg = tcfg or TargetingConfig()
    cam = FakeCamera(arena, cfg, rng, tcfg)
    ai = Autonomy(acfg or AutonomyConfig())
    turret = TurretAim(TurretConfig(enabled=True)) if cfg.turret else None
    drive = DifferentialDrive(DriveConfig())
    game = Game(GameConfig(max_health=10_000, reload_s=1.0), log=lambda *_: None)
    speed_scale = 0.6                # phone app default
    enemy_turn, enemy_turn_t = 0.0, 0.0
    blocked = pinned = long_stucks = 0
    first_hit = None
    states: dict[str, int] = {}
    cells = set()
    t = 0.0
    while t < cfg.match_s:
        follow, locked, env = cam.frame(me, enemy, t, turret.offset_deg if turret else 0.0)
        if turret:
            ai.camera_offset_deg = turret.offset_deg
            if not turret.centred():
                env = None
        f, tr, state, _ = ai.update(t, follow, 0.03, env, 0.03)
        if turret:                       # same glue as run_tank.py
            hull = turret.update(t, follow)
            if state == "track" and hull is not None:
                tr = hull
        states[state] = states.get(state, 0) + 1
        shot = None
        if ai.fire_request or locked:
            shot = game.fire(t, locked, "ai")
            if shot == "hit" and first_hit is None:
                first_hit = t
        left, right = drive.command(f, tr, speed_scale)
        ok = move(arena, me, left / 1000, right / 1000, cfg, others=[enemy])
        if not ok and abs(f) > 0.05:
            blocked += 1
            pinned += 1
            if pinned == int(3 / DT):
                long_stucks += 1
        else:
            pinned = 0
        # enemy: slow random wander that turns away from walls
        if cfg.enemy_speed > 0:
            if t >= enemy_turn_t:
                enemy_turn, enemy_turn_t = rng.uniform(-1.5, 1.5), t + rng.uniform(1, 3)
            v = cfg.enemy_speed / cfg.max_wheel_mps
            w = enemy_turn * cfg.track_width / 2 / cfg.max_wheel_mps
            if not move(arena, enemy, v - w, v + w, cfg, others=[me]):
                enemy.th = _wrap(enemy.th + math.pi * rng.uniform(0.5, 1.0))
        if trace is not None:
            trace.append({"t": round(t, 2), "x": round(me.x, 3), "y": round(me.y, 3), "th": round(me.th, 3),
                          "tur": round(turret.offset_deg, 1) if turret else 0.0,
                          "ex": round(enemy.x, 3), "ey": round(enemy.y, 3), "eth": round(enemy.th, 3),
                          "s": state, "r": _, "shot": shot if shot in ("hit", "miss") else None,
                          "see": follow.mode, "env": None if env is None else
                          [round(env.left, 2), round(env.centre, 2), round(env.right, 2)]})
        me.path.append((me.x, me.y))
        enemy.path.append((enemy.x, enemy.y))
        cells.add((int(me.x / 0.2), int(me.y / 0.2)))
        t += DT
    n_cells = (int(cfg.arena / 0.2)) ** 2
    return MatchResult(seed, game.shots, game.hits, first_hit, blocked, long_stucks,
                       len(cells) / n_cells, states, me, enemy, arena)


def summarise(results, label=""):
    n = len(results)
    shots = sum(r.shots for r in results)
    hits = sum(r.hits for r in results)
    firsts = [r.first_hit_s for r in results if r.first_hit_s is not None]
    total_ticks = sum(sum(r.states.values()) for r in results)
    state_share = {}
    for r in results:
        for k, v in r.states.items():
            state_share[k] = state_share.get(k, 0) + v
    return {
        "label": label, "matches": n,
        "hits_per_match": hits / n, "shots_per_match": shots / n,
        "accuracy": hits / shots if shots else 0.0,
        "matches_with_hit": len(firsts) / n,
        "median_first_hit_s": sorted(firsts)[len(firsts) // 2] if firsts else None,
        "blocked_pct": 100 * sum(r.blocked_ticks for r in results) / total_ticks,
        "stuck_over_3s_per_match": sum(r.long_stucks for r in results) / n,
        "coverage": sum(r.coverage for r in results) / n,
        "state_pct": {k: round(100 * v / total_ticks, 1) for k, v in sorted(state_share.items())},
    }


def draw(result: MatchResult, path: str, scale: int = 250):
    import cv2
    import numpy as np
    a = result.arena.cfg.arena
    size = int(a * scale)
    img = np.full((size, size, 3), 245, np.uint8)

    def px(x, y):
        return int(x * scale), int(size - y * scale)
    for b in result.arena.boxes:
        cv2.rectangle(img, px(b.x0, b.y1), px(b.x1, b.y0), (90, 90, 90), -1)
    for trail, col in ((result.enemy.path, (60, 60, 220)), (result.me.path, (40, 140, 40))):
        for p, q in zip(trail[::2], trail[2::2]):
            cv2.line(img, px(*p), px(*q), col, 1, cv2.LINE_AA)
    cv2.circle(img, px(*result.me.path[0]), 6, (40, 140, 40), 2)
    cv2.circle(img, px(*result.enemy.path[0]), 6, (60, 60, 220), 2)
    cv2.rectangle(img, (0, 0), (size - 1, size - 1), (0, 0, 0), 2)
    txt = f"seed {result.seed}: {result.hits} hits / {result.shots} shots, coverage {result.coverage:.0%}"
    cv2.putText(img, txt, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, "green = our AI, red = enemy, grey = boxes", (8, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.imwrite(path, img)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--matches", type=int, default=20)
    p.add_argument("--seconds", type=float, default=90)
    p.add_argument("--enemy-speed", type=float, default=0.10)
    p.add_argument("--compare", action="store_true", help="adaptive memory on vs off")
    p.add_argument("--png", help="draw the first match to this PNG")
    p.add_argument("--turret", action="store_true", help="camera and gun on a panning turret")
    a = p.parse_args()
    cfg = SimConfig(match_s=a.seconds, enemy_speed=a.enemy_speed, turret=a.turret)
    variants = [("adaptive", AutonomyConfig())]
    if a.compare:
        variants.append(("no memory", AutonomyConfig(adaptive=False)))
    for label, acfg in variants:
        res = [run_match(s, cfg, acfg) for s in range(a.matches)]
        s = summarise(res, label)
        print(f"\n== {label}: {s['matches']} matches x {a.seconds:.0f} s ==")
        for k, v in s.items():
            if k not in ("label", "matches"):
                print(f"  {k:24} {v if not isinstance(v, float) else round(v, 2)}")
        if a.png and label == "adaptive":
            draw(res[0], a.png)
            print(f"  drew match 0 -> {a.png}")


if __name__ == "__main__":
    main()
