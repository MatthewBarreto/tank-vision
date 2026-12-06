"""Phone controller: a small web server on the Pi. No app to install.

Open http://<pi-address>:8080 on a phone on the same Wi-Fi (or with the Pi
joined to the phone's hotspot). The page has a joystick, MANUAL / AUTO / STOP
buttons and a speed slider. Standard library only.

API (JSON):
    GET  /api/status                       -> current mode, motors, vision, link
    POST /api/drive  {"forward","turn","speed"}   joystick, sent ~15x/s while held
    POST /api/raw    {"left","right","speed"}     TEST mode: each track directly
    POST /api/mode   {"mode": "manual"|"auto"|"stop"|"test"}
    POST /api/ping   {}                    heartbeat while the page is open
    POST /api/fire   {}                    pull the trigger (hit scan)
    POST /api/game/autofire {"on": bool}
    POST /api/game/reset {}                rematch (also resets the other tank if linked)
    POST /api/game/damage {}               the OTHER tank's Pi reports it hit us
    GET  /api/settings                     drive settings (speed cap, turning, trims, flips)
    POST /api/settings {"max_speed": 0.6, "left_invert": true, ...}   change and save
If a key is set (--key), every /api request must send header X-Tank-Key, and
the page must be opened as http://<pi>:8080/?key=<key>.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time

from .mode_manager import ModeManager

WEB = Path(__file__).with_name("web")
STATIC = {  # path -> (file, content type). Only these files are served.
    "/": ("controller.html", "text/html; charset=utf-8"),
    "/index.html": ("controller.html", "text/html; charset=utf-8"),
    "/manifest.webmanifest": ("manifest.webmanifest", "application/manifest+json"),
    "/icon.svg": ("icon.svg", "image/svg+xml"),
    "/leopard.svg": ("leopard.svg", "image/svg+xml"),
    "/logo.png": ("logo.png", "image/png"),          # splash logo; leopard.svg is the fallback
    "/logo-512.png": ("logo-512.png", "image/png"),  # home-screen icon
}


def make_server(modes: ModeManager, status_fn, host: str = "0.0.0.0", port: int = 8080,
                key: str | None = None, clock=time.monotonic, settings=None,
                game=None, is_locked=lambda now: False) -> ThreadingHTTPServer:
    """settings: object with get() -> dict and set(dict) -> dict (SettingsStore), or None.
    game: raspberry_pi.game.Game or None. is_locked(now): vision has the target in the crosshair."""
    files = {path: ((WEB / name).read_bytes(), ctype) for path, (name, ctype) in STATIC.items()
             if (WEB / name).exists()}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # keep the terminal for drive logs
            pass

        def _json(self, code: int, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _authorised(self) -> bool:
            if key and self.headers.get("X-Tank-Key") != key:
                self._json(403, {"error": "bad key"})
                return False
            return True

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in files:
                body, ctype = files[path]
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/status":
                if self._authorised():
                    self._json(200, status_fn())
            elif path == "/api/settings":
                if self._authorised():
                    self._json(200, settings.get() if settings else {})
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            if not self._authorised():
                return
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if n > 4096:
                    raise ValueError("body too large")
                data = json.loads(self.rfile.read(n) or b"{}")
                now = clock()
                if self.path == "/api/drive":
                    modes.joystick(float(data.get("forward", 0)), float(data.get("turn", 0)), now,
                                   None if data.get("speed") is None else float(data["speed"]))
                elif self.path == "/api/raw":
                    modes.raw(float(data.get("left", 0)), float(data.get("right", 0)), now,
                              None if data.get("speed") is None else float(data["speed"]))
                elif self.path == "/api/settings":
                    if settings is None:
                        raise ValueError("settings are not available")
                    self._json(200, settings.set(data))
                    return
                elif self.path.startswith("/api/fire") or self.path.startswith("/api/game/"):
                    if game is None:
                        raise ValueError("game is not running")
                    if self.path == "/api/fire":
                        result = game.fire(now, is_locked(now), "trigger")
                        self._json(200, {**status_fn(), "shot": result})
                        return
                    if self.path == "/api/game/autofire":
                        game.set_auto_fire(bool(data.get("on")))
                    elif self.path == "/api/game/reset":
                        game.reset(notify=not data.get("from_peer"))
                    elif self.path == "/api/game/damage":
                        game.take_damage()
                    else:
                        self._json(404, {"error": "not found"})
                        return
                elif self.path == "/api/mode":
                    modes.set_mode(str(data.get("mode")), now)
                elif self.path == "/api/ping":
                    modes.heartbeat(now)
                else:
                    self._json(404, {"error": "not found"})
                    return
            except (ValueError, TypeError) as e:
                self._json(400, {"error": str(e)})
                return
            self._json(200, status_fn())

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server


def serve_in_background(server: ThreadingHTTPServer) -> threading.Thread:
    t = threading.Thread(target=server.serve_forever, name="phone-server", daemon=True)
    t.start()
    return t
