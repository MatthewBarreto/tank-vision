"""Vision -> autonomy -> wheel commands, on SYNTHETIC frames (no camera).

Shows the wiring is right (target on the right -> tank turns right); it does
not show the real camera sees the real target this way.
"""
import time

import pytest

pytest.importorskip("cv2")

from raspberry_pi.autonomy import SEARCH, TRACK, Autonomy, AutonomyConfig  # noqa: E402
from raspberry_pi.differential_drive import DifferentialDrive  # noqa: E402
from raspberry_pi.vision_worker import VisionWorker  # noqa: E402
from tests.synthetic import blank, cup_scene, to_bgr  # noqa: E402


class FrameList:
    def __init__(self, frames):
        self.frames = frames

    def __enter__(self):
        return iter((f, i, {}) for i, f in enumerate(self.frames))

    def __exit__(self, *exc):
        return False


def run_worker(frames):
    w = VisionWorker(source=FrameList(frames), log=lambda *_: None).start()
    w._thread.join(timeout=10)
    assert w.error is None
    return w


def test_target_on_right_turns_tank_right():
    w = run_worker([cup_scene(cx=520)] * 8)
    follow, age = w.latest(time.monotonic())
    assert follow.mode == "tracking" and follow.turn > 0
    f, t, state, _ = Autonomy().update(time.monotonic(), follow, age)
    assert state == TRACK
    left, right = DifferentialDrive().command(f, t)
    assert left > right                    # right turn: left track faster


def test_empty_scene_leads_to_search():
    w = run_worker([to_bgr(blank())] * 5)
    follow, age = w.latest(time.monotonic())
    a = Autonomy(AutonomyConfig(lost_grace_s=0.0))
    now = time.monotonic()
    a.update(now, follow, age)
    assert a.update(now + 0.01, follow, age)[2] == SEARCH


def test_worker_reports_free_space_and_motion():
    w = run_worker([to_bgr(blank())] * 6)
    env, age = w.latest_env(time.monotonic())
    assert env is not None and age is not None
    assert env.centre > 0.9                      # plain synthetic floor: nothing in the way
