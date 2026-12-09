"""Live camera view for the phone page, on SYNTHETIC frames (no camera)."""
import time
import urllib.request
import urllib.error

import pytest

pytest.importorskip("cv2")

from raspberry_pi.mode_manager import ModeManager  # noqa: E402
from raspberry_pi.phone_server import make_server, serve_in_background  # noqa: E402
from raspberry_pi.vision_worker import VisionWorker  # noqa: E402
from tests.synthetic import cup_scene  # noqa: E402
from test_autonomy_vision import FrameList  # noqa: E402


def test_vision_worker_keeps_a_jpeg_of_the_view():
    w = VisionWorker(source=FrameList([cup_scene(cx=320)] * 4), log=lambda *_: None)
    w.preview_interval_s = 0.0
    w.start()._thread.join(timeout=10)
    jpeg, seq = w.latest_jpeg()
    assert w.error is None and seq == 4
    assert jpeg[:2] == b"\xff\xd8"          # JPEG start marker


def _server(camera, key=None):
    server = make_server(ModeManager(), lambda: {"mode": "stop"}, host="127.0.0.1", port=0,
                         key=key, camera=camera)
    serve_in_background(server)
    return server, f"http://127.0.0.1:{server.server_address[1]}"


def test_camera_endpoints_with_key_in_query():
    jpeg = b"\xff\xd8fake\xff\xd9"
    server, url = _server(lambda: (jpeg, 1), key="42")
    try:
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(url + "/api/camera.jpg")
        assert e.value.code == 403
        with urllib.request.urlopen(url + "/api/camera.jpg?key=42") as r:
            assert r.headers["Content-Type"] == "image/jpeg" and r.read() == jpeg
        with urllib.request.urlopen(url + "/api/camera.mjpg?key=42") as r:
            assert r.headers["Content-Type"].startswith("multipart/x-mixed-replace")
            head = r.read(200)
            assert b"--frame" in head and jpeg in head
    finally:
        server.shutdown()


def test_camera_endpoint_without_camera_is_404():
    server, url = _server(None)
    try:
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(url + "/api/camera.mjpg")
        assert e.value.code == 404
    finally:
        server.shutdown()
