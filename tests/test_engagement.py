"""Frame-sequence test: detect -> track -> follow -> hit scan (synthetic only)."""
import cv2

from tank_vision.config import VisionConfig
from tank_vision.detector import CupDetector
from tank_vision.targeting import FollowController, HitScan
from tank_vision.tracker import Tracker
from tests import synthetic as syn

TANK = VisionConfig.load("config/red_tank.json")
SIZE = (640, 480)


def tank_frame(cx, half_len=90):
    """Red box hull (wider than tall) with dark tracks, centred at cx."""
    hsv = syn.blank()
    cv2.rectangle(hsv, (cx - half_len, 200), (cx + half_len, 290), (178, 230, 160), -1)   # hull
    cv2.rectangle(hsv, (cx - 40, 170), (cx + 40, 200), (178, 230, 140), -1)   # turret
    cv2.rectangle(hsv, (cx - 100, 290), (cx + 100, 315), (0, 0, 40), -1)     # tracks (dark)
    return syn.to_bgr(hsv)


def test_tank_profile_accepts_tank_cup_profile_rejects_it():
    # Side view (h/w ~0.4). Note: since min_aspect was lowered to 0.55 for the
    # real cup, a front-on tank (h/w ~0.65) passes the cup profile too. Shape
    # alone can no longer separate "cup" from "tank" in that range.
    frame = tank_frame(320, half_len=150)
    assert CupDetector(TANK).detect(frame).found
    r = CupDetector(VisionConfig()).detect(frame)
    assert not r.found and "too_wide" in r.candidates[0].reasons


def test_engagement_sequence_turns_toward_then_hits():
    det, trk = CupDetector(TANK), Tracker(TANK.tracker)
    follow, hs = FollowController(TANK.targeting), HitScan(TANK.targeting)
    log = []
    # Target starts right of centre and drifts to the crosshair (as if we turned).
    for i, cx in enumerate([460, 440, 420, 400, 380, 360, 340, 320, 320, 320, 320, 320]):
        r = det.detect(tank_frame(cx))
        b = r.best
        t = trk.update(None if b is None else (b.x, b.y, b.w, b.h))
        cmd = follow.update(t, SIZE)
        hit = hs.update(t, SIZE, i * 0.1)
        log.append((t.status, cmd.turn, hit))
    statuses = [s for s, _, _ in log]
    assert statuses[:2] == ["tentative", "tentative"] and statuses[2] == "confirmed"
    assert log[3][1] > 0                       # confirmed and right of centre: turn right
    hits = [h for _, _, h in log if h is not None]
    assert len(hits) == 1                      # exactly one hit, cooldown blocks the rest
    assert abs(hits[0].aim_x) < 0.1


def test_no_target_no_hit_no_motion():
    det, trk = CupDetector(TANK), Tracker(TANK.tracker)
    follow, hs = FollowController(TANK.targeting), HitScan(TANK.targeting)
    for i in range(10):
        r = det.detect(syn.to_bgr(syn.blank()))
        t = trk.update(None)
        cmd = follow.update(t, SIZE)
        assert cmd.mode == "stopped" and cmd.forward == 0 and cmd.turn == 0
        assert hs.update(t, SIZE, i) is None
