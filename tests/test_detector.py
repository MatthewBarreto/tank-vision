"""End-to-end on synthetic frames, including a regression against the legacy v0 code."""
import cv2

from legacy import red_cup_v0 as legacy
from tank_vision.detector import CupDetector
from tests import synthetic as syn


def legacy_detects(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return bool(legacy.find_candidates(legacy.make_mask(hsv)))


def test_legacy_fails_on_shaded_cup_reproducing_no_cup_shape():
    """Documents the suspected root cause (synthetic evidence only).

    Legacy mask2 needs S>=180 and 120<=V<=220, so the shadowed side and the
    specular stripe drop out; the cup splits into tall strips whose
    height/width exceeds MAX_ASPECT_RATIO=3.5, and nothing passes.
    """
    frame = syn.cup_scene(logo=False)
    assert not legacy_detects(frame)


def test_new_detector_finds_shaded_cup_with_full_bbox():
    frame = syn.cup_scene()
    r = CupDetector().detect(frame)
    assert r.found, r.explain()
    b = r.best
    # Cup spans x 265..375, y 200..400. Expect the box to cover most of it.
    assert b.x <= 275 and b.x + b.w >= 365, b.summary()
    assert b.y <= 205 and b.y + b.h >= 395, b.summary()


def test_cup_with_wrapped_hue_found():
    frame = syn.cup_scene(hue=1)
    assert CupDetector().detect(frame).found


def test_empty_scene_reports_no_red_region():
    r = CupDetector().detect(syn.to_bgr(syn.blank()))
    assert not r.found and "NO RED REGION" in r.explain()


def test_red_wall_is_rejected_and_cup_still_chosen():
    hsv = syn.blank()
    hsv[400:480, :] = (178, 230, 150)          # red floor strip / tabletop
    syn.draw_cup(hsv, top=120, height=180)
    r = CupDetector().detect(syn.to_bgr(hsv))
    assert r.found, r.explain()
    assert r.best.y < 140
    assert any("too_wide" in c.reasons for c in r.candidates)


def test_orange_object_ignored():
    hsv = syn.blank()
    syn.draw_cup(hsv, hue=15)                   # orange cup-shaped object
    assert not CupDetector().detect(syn.to_bgr(hsv)).found
