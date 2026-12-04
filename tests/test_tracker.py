from tank_vision.config import TrackerConfig
from tank_vision.tracker import Tracker, iou

BOX = (100, 100, 50, 80)


def test_iou():
    assert iou(BOX, BOX) == 1.0
    assert iou(BOX, (300, 300, 10, 10)) == 0.0


def test_confirm_after_n_hits():
    t = Tracker(TrackerConfig(confirm_hits=3))
    assert t.update(BOX).status == "tentative"
    assert t.update(BOX).status == "tentative"
    assert t.update(BOX).status == "confirmed"


def test_single_frame_false_positive_never_reported():
    t = Tracker(TrackerConfig(confirm_hits=3))
    t.update(BOX)
    s = t.update(None)
    assert not s.reportable and s.status == "searching"


def test_coast_then_lose():
    t = Tracker(TrackerConfig(confirm_hits=1, max_misses=2))
    t.update(BOX)
    assert t.update(None).status == "coasting"
    assert t.update(None).status == "coasting"
    assert t.update(None).status == "searching"


def test_coasting_recovers_same_id():
    t = Tracker(TrackerConfig(confirm_hits=1, max_misses=3))
    first = t.update(BOX).track_id
    t.update(None)
    s = t.update(BOX)
    assert s.status == "confirmed" and s.track_id == first


def test_distant_detection_does_not_hijack_confirmed_track():
    t = Tracker(TrackerConfig(confirm_hits=1, max_misses=3))
    tid = t.update(BOX).track_id
    s = t.update((500, 300, 50, 80))
    assert s.track_id == tid and s.status == "coasting"


def test_smoothing():
    t = Tracker(TrackerConfig(confirm_hits=1, smoothing=0.5))
    t.update((100, 100, 50, 80))
    s = t.update((110, 100, 50, 80))
    assert s.box[0] == 105
