"""Physical-size gating: only red regions consistent with the measured cup pass."""
import numpy as np
import pytest

from tank_vision import shape
from tank_vision.config import ObjectModelConfig, ShapeConfig, VisionConfig
from tank_vision.detector import CupDetector
from tests import synthetic as syn
from tests.test_shape import mask_with

# Example numbers for the test only (not the real cup): red region 0.10 m tall,
# 0.08 m wide, focal length 600 px.
MODEL = ObjectModelConfig(enabled=True, mode="red_region", red_height_m=0.10, red_width_m=0.08,
                          fx_px=600)


def cup_at(z, cx=320, cy=240):
    h, w = 600 * 0.10 / z, 600 * 0.08 / z
    x0, y0 = cx - w / 2, cy - h / 2
    return mask_with([(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)])


@pytest.mark.parametrize("z", [0.3, 0.6, 1.0, 1.5])
def test_correct_size_accepted_and_distance_estimated(z):
    r = shape.analyse(cup_at(z), ShapeConfig(), MODEL)[0]
    assert r.accepted, r.summary()
    assert r.distance_m == pytest.approx(z, rel=0.08)


def test_wrong_proportions_rejected_even_if_aspect_rule_passes():
    # 0.6 aspect passes ShapeConfig (min 0.55) but the cup's red region is 1.25.
    m = mask_with([(300, 220), (400, 220), (400, 280), (300, 280)])
    r = shape.analyse(m, ShapeConfig(), MODEL)[0]
    assert "size_mismatch" in r.reasons


def test_implausible_distance_rejected():
    # Right proportions but tiny: would be ~8 m away.
    m = mask_with([(318, 236), (324, 236), (324, 243), (318, 243)])
    r = shape.analyse(m, ShapeConfig(min_area_fraction=0), MODEL)[0]
    assert "implausible_distance" in r.reasons


def test_truncated_rejected():
    m = mask_with([(0, 200), (40, 200), (40, 250), (0, 250)])
    assert "truncated" in shape.analyse(m, ShapeConfig(), MODEL)[0].reasons


def test_taper_measured_and_optional_gate():
    tapered = mask_with([(270, 150), (370, 150), (355, 330), (285, 330)])
    straight = mask_with([(280, 150), (360, 150), (360, 330), (280, 330)])
    gate = ObjectModelConfig(enabled=True, mode="red_region", red_height_m=0.18, red_width_m=0.09, fx_px=600,
                             size_tolerance=0.5, min_taper=1.2)
    t = shape.analyse(tapered, ShapeConfig(), gate)[0]
    s = shape.analyse(straight, ShapeConfig(), gate)[0]
    assert t.taper > 1.25 and "no_taper" not in t.reasons
    assert s.taper == pytest.approx(1.0, abs=0.05) and "no_taper" in s.reasons


def test_disabled_model_changes_nothing():
    m = mask_with([(300, 220), (400, 220), (400, 280), (300, 280)])
    r = shape.analyse(m, ShapeConfig(), ObjectModelConfig())[0]
    assert r.red_box is None
    assert r.distance_m is None and "size_mismatch" not in r.reasons


def test_enabled_without_measurements_refused():
    with pytest.raises(ValueError):
        ObjectModelConfig(enabled=True)


def test_end_to_end_cup_vs_same_colour_wrong_size():
    """Same red, same frame: the cup-sized region wins, a red book-shaped patch is rejected."""
    cfg = VisionConfig.from_dict({"object_model": {"enabled": True, "mode": "red_region",
                                                   "red_height_m": 0.20, "red_width_m": 0.10,
                                                   "fx_px": 600, "size_tolerance": 0.35}})
    hsv = syn.blank()
    syn.draw_cup(hsv, cx=200, top=150, height=200, logo=False, highlight=False)  # ~0.6 m
    hsv[300:420, 400:620] = (178, 255, 160)   # red rectangle, wrong proportions
    r = CupDetector(cfg).detect(syn.to_bgr(hsv))
    assert r.found and r.best.x < 300, r.explain()
    assert any("size_mismatch" in c.reasons for c in r.candidates if c.x > 350)


# ---- whole cup with lid ------------------------------------------------------
DARK_BG = (100, 40, 90)   # not white-ish, so the lid has contrast


def whole_cup_cfg(**kw):
    om = {"enabled": True, "mode": "whole_cup", "red_height_m": 0.15, "red_width_m": 0.09,
          "fx_px": 600, "size_tolerance": 0.30}
    om.update(kw)
    return VisionConfig.from_dict({"object_model": om})


def scene_with_lid(lid=True, bg=DARK_BG, red_top=200, red_h=150, cx=320, half=45, lid_h=40):
    """Red body 150 px tall + 40 px white lid = 190 px whole cup.
    With fx=600 and a 0.15 m cup that is ~0.47 m away; width 90 px -> 0.6 m. Within 30%."""
    hsv = syn.blank(bg)
    hsv[red_top:red_top + red_h, cx - half:cx + half] = (178, 255, 160)
    if lid:
        hsv[red_top - lid_h:red_top, cx - half - 2:cx + half + 2] = (0, 10, 235)
    return syn.to_bgr(hsv)


def test_whole_cup_box_includes_lid_and_passes():
    r = CupDetector(whole_cup_cfg()).detect(scene_with_lid())
    assert r.found, r.explain()
    assert r.best.lid_rows >= 38 and r.best.y <= 162 and r.best.h >= 188
    assert r.best.red_box == (275, 200, 90, 150)


def test_red_block_without_lid_rejected():
    r = CupDetector(whole_cup_cfg()).detect(scene_with_lid(lid=False))
    assert not r.found and "no_lid" in r.candidates[0].reasons


def test_lid_growth_does_not_run_into_white_wall():
    r = CupDetector(whole_cup_cfg()).detect(scene_with_lid(bg=(100, 20, 200)))
    c = r.candidates[0]
    assert c.lid_rows == 0          # wall and lid indistinguishable: no lid claimed
    assert "no_lid" in c.reasons


def test_white_wall_allowed_when_lid_not_required():
    # Without a visible lid the box is the red body only (150x90), which does
    # not match whole-cup proportions (0.15 x 0.09) within 30%: still rejected.
    cfg = whole_cup_cfg(require_lid=False)
    r = CupDetector(cfg).detect(scene_with_lid(bg=(100, 20, 200)))
    assert "no_lid" not in r.candidates[0].reasons


def test_whole_cup_wrong_proportions_rejected():
    # Wide red block with a lid on top: whole box ~ 0.6 h/w, cup is ~1.7.
    r = CupDetector(whole_cup_cfg()).detect(scene_with_lid(red_h=60, half=80, red_top=250, lid_h=15))
    assert not r.found
    assert "size_mismatch" in r.candidates[0].reasons
