"""Camera free-space sensing on SYNTHETIC frames.

These show the logic works on clean made-up images (grey floor, coloured
walls). They do not show the real arena floor and walls look like this.
"""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from raspberry_pi.obstacles import FloorSensor, MotionMeter, ObstacleReport  # noqa: E402

H, W = 480, 640
FLOOR = (120, 125, 130)      # BGR grey-ish floor
WALL = (40, 60, 160)         # BGR brown/red-ish wall


def scene(wall_rows_by_third=(0, 0, 0)):
    """Floor everywhere, with a wall filling each third of the image from the
    top down to the given row (bigger row = wall nearer)."""
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = FLOOR
    rng = np.random.default_rng(0)
    img = np.clip(img.astype(int) + rng.integers(-6, 7, img.shape), 0, 255).astype(np.uint8)
    for i, row in enumerate(wall_rows_by_third):
        img[:row, i * W // 3:(i + 1) * W // 3] = WALL
    return img


def test_open_floor_is_free_everywhere():
    r = FloorSensor().measure(scene((0, 0, 0)))
    assert min(r.left, r.centre, r.right) > 0.9


def test_far_wall_above_horizon_does_not_count():
    r = FloorSensor().measure(scene((200, 200, 200)))   # horizon band starts at 0.45*480=216
    assert r.centre > 0.9


def test_close_wall_ahead_blocks_centre():
    r = FloorSensor().measure(scene((0, 400, 0)))
    assert r.centre < 0.35 and r.left > 0.9 and r.right > 0.9


def test_wall_on_left_steers_right():
    r = FloorSensor().measure(scene((380, 260, 0)))
    assert r.left < r.centre < r.right
    assert r.freest_side == 1.0 and r.balance > 0


def test_thin_tape_line_is_not_a_wall():
    img = scene((0, 0, 0))
    img[400:403, :] = (255, 255, 255)                     # 3 px white line across the floor
    r = FloorSensor().measure(img)
    assert r.centre > 0.9


def test_motion_meter_still_vs_moving():
    m = MotionMeter(interval_s=0.25)
    img = scene((0, 300, 0))
    m.update(img, 0.0)
    assert m.update(img, 0.3) < 0.5                      # same view -> not moving
    shifted = np.roll(img, 40, axis=1)
    assert m.update(shifted, 0.6) > 2.0                  # view changed -> moving


def test_report_helpers():
    r = ObstacleReport(0.2, 0.5, 0.8)
    assert r.freest_side == 1.0 and r.balance == pytest.approx(0.6)
