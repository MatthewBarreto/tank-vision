"""Run the tank on the Raspberry Pi: autonomy + phone control -> Pico -> motors.

    python3 tank-control/run_tank.py                    # Pico on USB, camera on, starts in STOP
    python3 tank-control/run_tank.py --mode auto        # drive itself straight away (no phone needed)
    python3 tank-control/run_tank.py --dry-run          # no Pico: print motor commands instead
    python3 tank-control/run_tank.py --no-camera        # phone driving only
    python3 tank-control/run_tank.py --key 4821         # phone must open http://<pi>:8080/?key=4821
    python3 tank-control/run_tank.py --require-phone    # AUTO stops if the phone page goes away
    python3 tank-control/run_tank.py --dry-run --no-camera --practice   # every shot counts as on target
    python3 tank-control/run_tank.py --peer http://192.168.1.42:8080     # tell the other tank when we hit it

Settings changed in the phone app (speed cap, turning, trims, flipping a track)
are saved to tank-control/settings.json and loaded on the next start.

Phone: open http://<pi-address>:8080 (find the address with `hostname -I`).
Ctrl-C stops the motors and exits.
"""
import argparse
from dataclasses import fields
import json
from pathlib import Path
import signal
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))          # pico/ and raspberry_pi/
sys.path.insert(0, str(HERE.parent))   # tank_vision/

from raspberry_pi.autonomy import Autonomy, AutonomyConfig  # noqa: E402
from raspberry_pi.differential_drive import DifferentialDrive, DriveConfig  # noqa: E402
from raspberry_pi.game import Game, GameConfig, http_peer  # noqa: E402
from raspberry_pi.mode_manager import ModeManager, MODES, STOP  # noqa: E402
from raspberry_pi.phone_server import make_server, serve_in_background  # noqa: E402
from raspberry_pi.serial_bridge import DryRunBridge, SerialBridge  # noqa: E402
from raspberry_pi.settings_store import SettingsStore  # noqa: E402
from raspberry_pi.turret_aim import TurretAim, TurretConfig  # noqa: E402

CONTROL_HZ = 20
DEFAULT_SETTINGS = HERE / "settings.json"


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def load_settings(path):
    """Optional JSON: {"drive": {...DriveConfig}, "autonomy": {...AutonomyConfig},
    "obstacles": {...ObstacleConfig (camera wall sensing)}}."""
    if not path or not Path(path).exists():
        return DriveConfig(), AutonomyConfig()
    data = json.loads(Path(path).read_text())
    return DriveConfig(**data.get("drive", {})), AutonomyConfig(**known(AutonomyConfig, data.get("autonomy", {})))


def known(cls, values: dict) -> dict:
    """Drop settings this version does not know (e.g. from an older settings.json) instead of crashing."""
    names = {f.name for f in fields(cls)}
    extra = sorted(set(values) - names)
    if extra:
        log(f"SETTINGS ignoring unknown {cls.__name__} keys: {', '.join(extra)}")
    return {k: v for k, v in values.items() if k in names}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="auto", help="Pico serial port, e.g. /dev/ttyACM0 (default: find it)")
    p.add_argument("--dry-run", action="store_true", help="no Pico; print motor commands")
    p.add_argument("--mode", choices=MODES, default=STOP, help="starting mode (default stop)")
    p.add_argument("--http-port", type=int, default=8080)
    p.add_argument("--key", help="require this key from the phone page")
    p.add_argument("--require-phone", action="store_true", help="AUTO stops when the phone page is gone")
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--vision-config", help="tank_vision JSON config, e.g. config/red_cup.json")
    p.add_argument("--rotate180", action="store_true")
    p.add_argument("--practice", action="store_true",
                   help="no target needed: every shot counts as locked on (to try the game screen)")
    p.add_argument("--health", type=int, default=7, help="hits it takes to destroy a tank (default 7)")
    p.add_argument("--reload", type=float, default=1.0, help="seconds between shots (default 1.0)")
    p.add_argument("--peer", help="the other tank's controller URL, e.g. http://192.168.1.42:8080")
    p.add_argument("--peer-key", help="the other tank's --key, if it uses one")
    p.add_argument("--settings", default=str(DEFAULT_SETTINGS),
                   help="tank-control JSON settings, loaded at start and saved from the phone app "
                        "(default tank-control/settings.json)")
    a = p.parse_args()
    # systemd and `kill` send SIGTERM: treat it like Ctrl-C so the motors stop.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))

    drive_cfg, auto_cfg = load_settings(a.settings)
    sdata = json.loads(Path(a.settings).read_text()) if a.settings and Path(a.settings).exists() else {}
    turret = TurretAim(TurretConfig(**known(TurretConfig, sdata.get("turret", {}))))
    if turret.cfg.enabled:
        log("TURRET aiming on (camera on the turret); set TURRET_ENABLED = True in pico/config.py too")
    drive, autonomy = DifferentialDrive(drive_cfg), Autonomy(auto_cfg)
    modes = ModeManager(start_mode=a.mode, require_phone_in_auto=a.require_phone)

    vision = None
    if not a.no_camera:
        from raspberry_pi.vision_worker import VisionWorker
        from raspberry_pi.obstacles import ObstacleConfig
        data = json.loads(Path(a.settings).read_text()) if a.settings and Path(a.settings).exists() else {}
        vision = VisionWorker(a.vision_config, rotate180=a.rotate180, log=log,
                              obstacle_cfg=ObstacleConfig(**known(ObstacleConfig, data.get("obstacles", {})))).start()

    state = {"motors": (0, 0), "reason": "starting", "auto": "wait", "pico_ok": a.dry_run}

    def status():
        v = {"track": "off", "hits": 0, "fps": 0.0, "error": None}
        if vision is not None:
            v = {"track": vision.track_status, "hits": vision.hits,
                 "fps": round(vision.fps, 1), "error": vision.error}
        now = time.monotonic()
        return {"mode": modes.mode, "reason": state["reason"], "motors": list(state["motors"]),
                "locked": is_locked(now), "practice": a.practice, "game": game.snapshot(now),
                "auto_state": state["auto"], "vision": v,
                "pico": "dry-run" if a.dry_run else ("ok" if state["pico_ok"] else "no reply")}

    peer = http_peer(a.peer, a.peer_key, log=log) if a.peer else None
    game = Game(GameConfig(max_health=a.health, reload_s=a.reload), peer=peer, log=log)

    def is_locked(now):
        if a.practice:
            return True
        return vision is not None and vision.is_locked(now)

    store = SettingsStore(drive, a.settings, log=log)
    server = make_server(modes, status, port=a.http_port, key=a.key, settings=store,
                         game=game, is_locked=is_locked,
                         camera=vision.latest_jpeg if vision is not None else None)
    serve_in_background(server)
    log(f"PHONE CONTROLLER on http://<this-pi>:{a.http_port}/" + (f"?key={a.key}" if a.key else ""))
    log(f"START mode={modes.mode}")

    bridge = DryRunBridge(log=log) if a.dry_run else SerialBridge(a.port, log=log)
    period = 1.0 / CONTROL_HZ
    last_ping, last_log_key = 0.0, None
    try:
        with bridge:
            next_t = time.monotonic()
            while True:
                now = time.monotonic()
                follow, age = vision.latest(now) if vision else (None, None)
                env, env_age = vision.latest_env(now) if vision else (None, None)
                if turret.cfg.enabled:
                    autonomy.camera_offset_deg = turret.offset_deg
                    if not turret.centred():
                        env = None        # wall sensing assumes the camera faces straight ahead
                af, at, astate, areason = autonomy.update(now, follow, age, env, env_age)
                d = modes.decide(now, af, at, areason)
                if turret.cfg.enabled:
                    # Camera on the turret: the turret aims, the hull turns to follow it.
                    hull = turret.update(now, follow if d.source == "auto" and age is not None
                                         and age <= autonomy.cfg.vision_stale_s else None)
                    if d.source == "auto" and astate == "track" and hull is not None:
                        d.turn = hull
                    pan_tilt = turret.command()
                    if pan_tilt != state.get("turret") or now - state.get("turret_t", 0) > 0.5:
                        bridge.turret(*pan_tilt)
                        state.update(turret=pan_tilt, turret_t=now)
                if d.source != "auto":
                    autonomy.reset()      # start fresh (search toward last side) when AUTO resumes
                    astate = "off"
                if game.outcome == "lose":
                    d.forward = d.turn = 0.0
                    d.wheels = None
                    d.reason = "destroyed: tap REMATCH"
                elif d.source == "auto" and (autonomy.fire_request or is_locked(now)) and not a.practice:
                    # AI trigger: fires when the enemy is NEAR the crosshair, so it can miss.
                    game.fire(now, is_locked(now), "ai")
                elif d.source == "manual" and game.cfg.auto_fire and is_locked(now) and not a.practice:
                    game.fire(now, True, "auto")
                if d.wheels is not None:
                    left, right = drive.raw_command(*d.wheels, d.speed_scale)
                else:
                    left, right = drive.command(d.forward, d.turn, d.speed_scale)
                bridge.send_motors(left, right)   # every tick, zeros too: keeps the Pico watchdog fed
                state.update(motors=(left, right), reason=d.reason, auto=astate)

                if now - last_ping >= 1.0:
                    bridge.ping()
                    last_ping = now
                    state["pico_ok"] = a.dry_run or (now - bridge.last_rx < 3.0)
                log_key = (d.source, d.reason, astate)
                if log_key != last_log_key:
                    log(f"{d.source.upper():6} {d.reason}  motors={left},{right}")
                    last_log_key = log_key

                next_t += period
                time.sleep(max(0.0, next_t - time.monotonic()))
                if time.monotonic() - next_t > 0.5:   # fell far behind; don't burst
                    next_t = time.monotonic()
    except KeyboardInterrupt:
        log("Ctrl-C: stopping")
    finally:
        server.shutdown()
        if vision:
            vision.stop()
        log("STOPPED")


if __name__ == "__main__":
    main()
