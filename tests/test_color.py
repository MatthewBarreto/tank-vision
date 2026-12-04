import numpy as np
import pytest

from tank_vision import color
from tank_vision.config import ColorConfig


def px(h, s, v):
    return np.array([[[h, s, v]]], np.uint8)


@pytest.mark.parametrize("center,tol,expected", [
    (177, 4, [(173, 179), (0, 1)]),
    (179, 10, [(169, 179), (0, 9)]),
    (0, 10, [(0, 10), (170, 179)]),
    (60, 10, [(50, 70)]),
])
def test_hue_bands_wrap(center, tol, expected):
    assert color.hue_bands(center, tol) == expected


@pytest.mark.parametrize("h,s,v", [
    (178, 255, 170),  # reported cup sample (first)
    (179, 255, 169),  # reported cup sample (first)
    (176, 253, 137),  # Pi run sample, 2026-12-04
    (177, 240, 80),   # same cup, shadowed side (legacy mask2 dropped V < 120)
    (1, 230, 150),    # red that wrapped just past 179
    (178, 190, 200),  # slightly desaturated edge
    (178, 255, 235),  # bright part (legacy mask2 dropped V > 220)
])
def test_cup_red_variants_are_in_mask(h, s, v):
    assert color.threshold(px(h, s, v), ColorConfig())[0, 0] == 255


@pytest.mark.parametrize("h,s,v,why", [
    (15, 200, 200, "orange (legacy mask1 accepted H<=20)"),
    (12, 90, 160, "skin / wood tone"),
    (8, 120, 200, "light skin, reported leaking on the Pi"),
    (5, 160, 110, "brown door, reported leaking on the Pi"),
    (3, 170, 90, "dark reddish-brown wood"),
    (175, 140, 180, "desaturated red/pink fabric"),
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


def test_suggest_range_from_clicks():
    samples = [{"h": 176, "s": 255, "v": 137, "s_range": (253, 255), "v_range": (136, 139)},
               {"h": 179, "s": 255, "v": 170, "s_range": (255, 255), "v_range": (169, 170)},
               {"h": 1, "s": 240, "v": 90, "s_range": (235, 245), "v_range": (88, 92)}]
    r = color.suggest_range(samples)
    assert r["hue_center"] in (178, 179)
    assert r["hue_tolerance"] <= 8
    assert r["sat_min"] == 195 and r["val_min"] == 38
    cfg = ColorConfig(**r)
    for s in samples:
        assert color.threshold(px(s["h"], s["s"], s["v"]), cfg)[0, 0] == 255


def test_close_fills_logo_hole_but_open_removes_speckle():
    cfg = ColorConfig()
    mask = np.zeros((100, 100), np.uint8)
    mask[20:80, 30:70] = 255
    mask[48:52, 30:70] = 0          # thin gap (e.g. highlight stripe)
    mask[5, 5] = 255                # single noise pixel
    out = color.clean(mask, cfg)
    assert out[50, 50] == 255
    assert out[5, 5] == 0
