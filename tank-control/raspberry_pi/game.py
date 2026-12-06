"""Game rules: health, firing, hit scan, and the link to the other tank.

- Each tank has `max_health` (7) hit points. Our hits lower the ENEMY bar;
  hits the other tank lands on us lower OUR bar.
- Firing is hit scan (instant, no projectile): a shot HITS only if the vision
  has a confirmed target under the crosshair at that moment ("locked").
  Otherwise it is a miss. After any shot the gun reloads for `reload_s`.
- Auto-fire: when on, the tank fires by itself whenever it is locked and loaded.
  In AUTO the AI pulls the trigger itself when the enemy is near the
  crosshair (source "ai"), so its shots can hit or miss.
- At 0 health our tank is destroyed: the control loop stops the motors until a
  rematch. At 0 enemy health we win and firing stops.
- Optional link: with a peer URL, each of our hits is also sent to the other
  tank's Pi (POST /api/game/damage) so its OWN bar drops, and a rematch resets both.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import itertools
import json
import threading
import urllib.request


@dataclass
class GameConfig:
    max_health: int = 7
    reload_s: float = 1.0
    auto_fire: bool = True

    def __post_init__(self):
        if self.max_health < 1 or self.reload_s < 0:
            raise ValueError("max_health >= 1 and reload_s >= 0")


class Game:
    def __init__(self, cfg: GameConfig | None = None, peer=None, log=print):
        self.cfg = cfg or GameConfig()
        self.peer = peer           # callable(path, body) used to notify the other tank, or None
        self.log = log
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self.events: deque[dict] = deque(maxlen=20)
        self.reset(notify=False)

    # ----- state -----
    def reset(self, notify: bool = True):
        with self._lock:
            self.health = self.cfg.max_health
            self.enemy_health = self.cfg.max_health
            self.shots = self.hits = 0
            self.last_shot: float | None = None
            self._event("reset", "Rematch! Full health.")
        if notify and self.peer:
            self.peer("/api/game/reset", {"from_peer": True})

    @property
    def outcome(self) -> str | None:
        if self.health <= 0:
            return "lose"
        if self.enemy_health <= 0:
            return "win"
        return None

    def reload_left(self, now: float) -> float:
        if self.last_shot is None:
            return 0.0
        return max(0.0, self.cfg.reload_s - (now - self.last_shot))

    def _event(self, kind: str, text: str):
        self.events.append({"id": next(self._ids), "kind": kind, "text": text})

    # ----- actions -----
    def fire(self, now: float, locked: bool, source: str = "trigger") -> str:
        """-> hit | miss | reloading | over"""
        with self._lock:
            if self.outcome:
                return "over"
            if self.reload_left(now) > 0:
                return "reloading"
            self.last_shot = now
            self.shots += 1
            if not locked:
                if source == "trigger":
                    self._event("miss", "Miss: no target in the crosshair")
                elif source == "ai":
                    self._event("miss", "AI shot missed")
                return "miss"
            self.hits += 1
            self.enemy_health -= 1
            if self.enemy_health <= 0:
                self._event("win", "ENEMY DESTROYED!")
            else:
                self._event("hit", f"HIT! Enemy {self.enemy_health}/{self.cfg.max_health}")
        self.log(f"HIT ({source}) enemy health {max(self.enemy_health, 0)}/{self.cfg.max_health}")
        if self.peer:
            self.peer("/api/game/damage", {})
        return "hit"

    def take_damage(self) -> int:
        with self._lock:
            if self.outcome:
                return self.health
            self.health -= 1
            if self.health <= 0:
                self._event("lose", "YOU WERE DESTROYED")
            else:
                self._event("damage", f"You were hit! {self.health}/{self.cfg.max_health}")
        self.log(f"DAMAGE taken, health {max(self.health, 0)}/{self.cfg.max_health}")
        return self.health

    def set_auto_fire(self, on: bool):
        self.cfg.auto_fire = bool(on)

    def snapshot(self, now: float) -> dict:
        with self._lock:
            return {"health": max(self.health, 0), "enemy_health": max(self.enemy_health, 0),
                    "max_health": self.cfg.max_health, "shots": self.shots, "hits": self.hits,
                    "reload_left": round(self.reload_left(now), 2), "reload_s": self.cfg.reload_s,
                    "auto_fire": self.cfg.auto_fire, "outcome": self.outcome,
                    "events": list(self.events)[-5:]}


def http_peer(base_url: str, key: str | None = None, log=print):
    """Returns peer(path, body) that POSTs to the other tank in the background."""
    base_url = base_url.rstrip("/")

    def send(path: str, body: dict):
        def run():
            headers = {"Content-Type": "application/json"}
            if key:
                headers["X-Tank-Key"] = key
            req = urllib.request.Request(base_url + path, data=json.dumps(body).encode(), headers=headers)
            try:
                urllib.request.urlopen(req, timeout=2).read()
            except Exception as e:  # other tank off or out of Wi-Fi range
                log(f"PEER {path} failed: {e}")
        threading.Thread(target=run, daemon=True).start()
    return send
