import pytest

from tank_vision.config import TargetingConfig
from tank_vision.targeting import FollowController, HitScan, aim_error, on_target
from tank_vision.tracker import TrackState

SIZE = (640, 480)
CENTERED = (290.0, 180.0, 60.0, 120.0)     # box centred on (320, 240)
RIGHT = (500.0, 180.0, 60.0, 120.0)


def track(box, status="confirmed", tid=1):
    return TrackState(track_id=tid, status=status, box=box, hits=5)


def test_aim_error_sign_and_scale():
    assert aim_error(CENTERED, SIZE, TargetingConfig()) == (0.0, 0.0)
    ax, _ = aim_error(RIGHT, SIZE, TargetingConfig())
    assert ax == pytest.approx((530 - 320) / 320)


def test_on_target_respects_margin():
    cfg = TargetingConfig(hit_margin=0.15)
    assert on_target(CENTERED, SIZE, cfg)
    # crosshair 5 px inside the left edge: outside the shrunk box
    assert not on_target((315.0, 180.0, 60.0, 120.0), SIZE, cfg)


def test_follow_turns_toward_target_and_clamps():
    cmd = FollowController(TargetingConfig(max_turn=0.6)).update(track(RIGHT), SIZE)
    assert cmd.mode == "tracking" and 0 < cmd.turn <= 0.6


def test_follow_turns_in_place_when_far_off_axis():
    small_far_right = (590.0, 230.0, 20.0, 40.0)   # far away AND off axis
    cmd = FollowController().update(track(small_far_right), SIZE)
    assert cmd.turn > 0 and cmd.forward == 0.0


def test_follow_drives_forward_when_far_and_backs_off_when_close():
    c = FollowController(TargetingConfig(follow_height_fraction=0.35))
    far = c.update(track((310.0, 220.0, 20.0, 40.0)), SIZE)        # 8% of frame height
    close = c.update(track((200.0, 0.0, 240.0, 480.0)), SIZE)      # 100% of frame height
    assert far.forward > 0 and close.forward < 0


def test_follow_stops_without_confirmed_fresh_track():
    c = FollowController()
    for status in ("searching", "tentative"):
        assert c.update(track(CENTERED, status), SIZE).mode == "stopped"
    held = c.update(track(CENTERED, "coasting"), SIZE)
    assert held.mode == "holding" and held.turn == 0 and held.forward == 0


def test_hit_needs_dwell_then_cools_down():
    h = HitScan(TargetingConfig(hit_dwell_frames=3, hit_cooldown_s=1.0))
    t = track(CENTERED)
    assert h.update(t, SIZE, 0.0) is None
    assert h.update(t, SIZE, 0.1) is None
    hit = h.update(t, SIZE, 0.2)
    assert hit is not None and hit.track_id == 1
    for i in range(3):                         # still on target, inside cooldown
        assert h.update(t, SIZE, 0.3 + i * 0.1) is None
    # Held on target through the cooldown: fires again as soon as it expires,
    # then needs a fresh dwell for the next one.
    assert h.update(t, SIZE, 1.25) is not None
    assert h.update(t, SIZE, 2.3) is None
    assert h.update(t, SIZE, 2.4) is None
    assert h.update(t, SIZE, 2.5) is not None


def test_no_hit_when_off_target_tentative_or_coasting():
    h = HitScan(TargetingConfig(hit_dwell_frames=1, hit_cooldown_s=0))
    assert h.update(track(RIGHT), SIZE, 0) is None
    assert h.update(track(CENTERED, "tentative"), SIZE, 1) is None
    assert h.update(track(CENTERED, "coasting"), SIZE, 2) is None


def test_dwell_resets_when_target_leaves_crosshair():
    h = HitScan(TargetingConfig(hit_dwell_frames=3, hit_cooldown_s=0))
    h.update(track(CENTERED), SIZE, 0)
    h.update(track(CENTERED), SIZE, 1)
    h.update(track(RIGHT), SIZE, 2)            # slips off
    assert h.update(track(CENTERED), SIZE, 3) is None
    assert h.update(track(CENTERED), SIZE, 4) is None
    assert h.update(track(CENTERED), SIZE, 5) is not None


def test_new_track_id_resets_dwell():
    h = HitScan(TargetingConfig(hit_dwell_frames=2, hit_cooldown_s=0))
    h.update(track(CENTERED, tid=1), SIZE, 0)
    assert h.update(track(CENTERED, tid=2), SIZE, 1) is None


def test_offset_reticle():
    cfg = TargetingConfig(reticle_x=0.8)
    assert on_target(RIGHT, SIZE, cfg)
    assert not on_target(CENTERED, SIZE, cfg)


def test_config_validation():
    with pytest.raises(ValueError):
        TargetingConfig(reticle_x=1.5)
    with pytest.raises(ValueError):
        TargetingConfig(hit_dwell_frames=0)
