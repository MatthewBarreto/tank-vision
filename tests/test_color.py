import numpy as np
import pytest

from tank_vision import color
from tank_vision.config import ColorConfig


def px(h, s, v):
    return np.array([[[h, s, v]]], np.uint8)


@pytest.mark.parametrize("center,tol,expected", [
    (179, 10, [(169, 179), (0, 9)]),
    (0, 10, [(0, 10), (170, 179)]),
    (60, 10, [(50, 70)]),
])
def test_hue_bands_wrap(center, tol, expected):
    assert color.hue_bands(center, tol) == expected


@pytest.mark.parametrize("h,s,v", [
    (178, 255, 170),  # reported cup sample
    (179, 255, 169),  # reported cup sample
    (177, 240, 80),   # same cup, shadowed side (legacy mask2 dropped V < 120)
    (2, 230, 150),    # red that wrapped past 179 to low hue
    (178, 150, 200),  # less saturated edge (legacy mask2 dropped S < 180)
    (178, 255, 235),  # bright part (legacy mask2 dropped V > 220)
])
def test_cup_red_variants_are_in_mask(h, s, v):
    assert color.threshold(px(h, s, v), ColorConfig())[0, 0] == 255


@pytest.mark.parametrize("h,s,v,why", [
    (15, 200, 200, "orange (legacy mask1 accepted H<=20)"),
    (12, 90, 160, "skin / wood tone"),
    (178, 40, 200, "pink-white, low saturation"),
    (178, 255, 30, "near black"),
    (120, 255, 200, "blue"),
])
def test_non_cup_colors_excluded(h, s, v, why):
    assert color.threshold(px(h, s, v), ColorConfig())[0, 0] == 0, why


def test_rejects_wrong_input():
    with pytest.raises(ValueError):
        color.threshold(np.zeros((4, 4), np.uint8), ColorConfig())


def test_config_validation():
    with pytest.raises(ValueError):
        ColorConfig(hue_center=180)
    with pytest.raises(ValueError):
        ColorConfig(sat_min=200, sat_max=100)


def test_sample_patch_circular_hue_mean():
    hsv = np.zeros((5, 5, 3), np.uint8)
    hsv[:, :] = (179, 255, 170)
    hsv[0:2, :] = (1, 255, 170)  # wraps; a naive mean would give ~108 (cyan)
    s = color.sample_patch(hsv, 2, 2, radius=2)
    assert s["h"] in (179, 0)
    assert s["s"] == 255 and s["v"] == 170


def test_close_fills_logo_hole_but_open_removes_speckle():
    cfg = ColorConfig()
    mask = np.zeros((100, 100), np.uint8)
    mask[20:80, 30:70] = 255
    mask[48:52, 30:70] = 0          # thin gap (e.g. highlight stripe)
    mask[5, 5] = 255                # single noise pixel
    out = color.clean(mask, cfg)
    assert out[50, 50] == 255
    assert out[5, 5] == 0
