import cv2
import numpy as np

from tank_vision import shape
from tank_vision.config import ShapeConfig

FRAME = (480, 640)


def mask_with(poly):
    m = np.zeros(FRAME, np.uint8)
    cv2.fillPoly(m, [np.array(poly, np.int32)], 255)
    return m


def test_tapered_cup_accepted():
    m = mask_with([(265, 200), (375, 200), (360, 400), (280, 400)])
    r = shape.analyse(m, ShapeConfig())
    assert len(r) == 1 and r[0].accepted, r[0].summary()
    assert 1.6 < r[0].aspect < 2.0


def test_wide_blob_rejected_with_reason():
    m = mask_with([(100, 300), (500, 300), (500, 380), (100, 380)])
    r = shape.analyse(m, ShapeConfig())[0]
    assert not r.accepted and "too_wide" in r.reasons


def test_thin_strip_rejected_as_too_tall():
    m = mask_with([(300, 100), (320, 100), (320, 400), (300, 400)])
    r = shape.analyse(m, ShapeConfig())[0]
    assert "too_tall" in r.reasons


def test_small_region_rejected():
    m = mask_with([(10, 10), (20, 10), (20, 25), (10, 25)])
    assert "too_small" in shape.analyse(m, ShapeConfig())[0].reasons


def test_concave_shape_low_solidity():
    # U shape
    m = mask_with([(200, 100), (400, 100), (400, 400), (360, 400), (360, 140),
                   (240, 140), (240, 400), (200, 400)])
    r = shape.analyse(m, ShapeConfig())[0]
    assert "low_solidity" in r.reasons or "low_extent" in r.reasons


def test_ranking_puts_accepted_cup_first():
    m = mask_with([(100, 300), (500, 300), (500, 380), (100, 380)])
    m |= mask_with([(265, 60), (345, 60), (335, 200), (275, 200)])
    r = shape.analyse(m, ShapeConfig())
    assert r[0].accepted and r[0].y == 60


def test_edge_flag():
    m = mask_with([(0, 200), (60, 200), (60, 330), (0, 330)])
    assert shape.analyse(m, ShapeConfig())[0].touches_edge


def test_pi_run_cup_blob_now_accepted():
    """2026-12-04 Pi run: steady ~57x38 cup region (extent ~0.74) was rejected too_wide."""
    m = mask_with([(340, 185), (397, 185), (392, 223), (345, 223)])
    r = shape.analyse(m, ShapeConfig())[0]
    assert 0.6 < r.aspect < 0.75 and r.accepted, r.summary()
