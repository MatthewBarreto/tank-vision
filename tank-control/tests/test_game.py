"""Game rules: health, hit scan firing, reload, auto-fire, the peer link."""
import json
import urllib.request

import pytest

from raspberry_pi.game import Game, GameConfig
from raspberry_pi.mode_manager import ModeManager, STOP
from raspberry_pi.phone_server import make_server, serve_in_background


def quiet_game(**kw):
    sent = []
    g = Game(GameConfig(**kw), peer=lambda path, body: sent.append(path), log=lambda *_: None)
    return g, sent


def test_seven_hits_destroy_the_enemy():
    g, sent = quiet_game(reload_s=1.0)
    for i in range(7):
        assert g.fire(10.0 + i * 1.5, locked=True) == "hit"
    assert g.enemy_health == 0 and g.outcome == "win"
    assert sent.count("/api/game/damage") == 7
    assert g.fire(30, locked=True) == "over"


def test_shot_without_lock_misses_and_still_reloads():
    g, _ = quiet_game(reload_s=1.0)
    assert g.fire(0.0, locked=False) == "miss"
    assert g.enemy_health == 7
    assert g.fire(0.5, locked=True) == "reloading"
    assert g.fire(1.1, locked=True) == "hit"
    assert g.snapshot(1.1)["shots"] == 2


def test_taking_damage_and_rematch():
    g, sent = quiet_game(max_health=3)
    g.take_damage(); g.take_damage()
    assert g.health == 1 and g.outcome is None
    g.take_damage()
    assert g.outcome == "lose" and g.health == 0
    g.take_damage()                       # no negative health
    assert g.snapshot(0)["health"] == 0
    g.reset()
    assert g.health == 3 and g.enemy_health == 3 and "/api/game/reset" in sent
    kinds = [e["kind"] for e in g.snapshot(0)["events"]]
    assert kinds[-1] == "reset" and "lose" in kinds


def test_config_validation():
    with pytest.raises(ValueError):
        GameConfig(max_health=0)


def _post(port, path, body):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read())


def test_fire_and_damage_over_http():
    g, _ = quiet_game(reload_s=0)
    locked = {"on": False}
    modes = ModeManager(start_mode=STOP)
    server = make_server(modes, lambda: {"game": g.snapshot(0)}, host="127.0.0.1", port=0,
                         clock=lambda: 5.0, game=g, is_locked=lambda now: locked["on"])
    serve_in_background(server)
    port = server.server_address[1]
    try:
        assert _post(port, "/api/fire", {})["shot"] == "miss"
        locked["on"] = True
        out = _post(port, "/api/fire", {})
        assert out["shot"] == "hit" and out["game"]["enemy_health"] == 6
        assert _post(port, "/api/game/damage", {})["game"]["health"] == 6
        _post(port, "/api/game/autofire", {"on": False})
        assert g.cfg.auto_fire is False
        _post(port, "/api/game/reset", {"from_peer": True})
        assert g.health == 7 and g.enemy_health == 7
    finally:
        server.shutdown()
        server.server_close()


def test_two_tanks_linked_over_http():
    """Tank A's hit lowers tank B's own health bar through the real HTTP link."""
    import time
    from raspberry_pi.game import http_peer
    b = Game(GameConfig(), log=lambda *_: None)
    server_b = make_server(ModeManager(), lambda: {}, host="127.0.0.1", port=0, game=b)
    serve_in_background(server_b)
    try:
        a = Game(GameConfig(), peer=http_peer(f"http://127.0.0.1:{server_b.server_address[1]}", log=lambda *_: None),
                 log=lambda *_: None)
        a.fire(0, locked=True)
        for _ in range(50):
            if b.health == 6:
                break
            time.sleep(0.02)
        assert b.health == 6 and a.enemy_health == 6
    finally:
        server_b.shutdown()
        server_b.server_close()
