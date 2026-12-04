import json

import pytest

from tank_vision import messages
from tank_vision.config import VisionConfig
from tank_vision.detector import CupDetector
from tank_vision.tracker import Tracker
from tests import synthetic as syn


def test_message_round_trips_json_and_has_ros_fields():
    r = CupDetector().detect(syn.cup_scene())
    t = Tracker().update((r.best.x, r.best.y, r.best.w, r.best.h))
    m = messages.detection_message(frame_id="f1", stamp_ns=123, clock_id="c", data_origin="synthetic",
                                   image_size=(640, 480), detection=r.best, track=t)
    m2 = json.loads(json.dumps(m))
    assert m2["detected"] and m2["bbox"]["size_x"] > 0
    assert m2["results"][0]["class_id"] == messages.CLASS_ID
    assert m2["track"]["status"] == "tentative"


def test_lost_message_has_no_stale_box():
    m = messages.detection_message(frame_id="f", stamp_ns=1, clock_id="c", data_origin="live",
                                   image_size=(640, 480), detection=None)
    assert m["detected"] is False and m["bbox"] is None


def test_bad_origin_rejected():
    with pytest.raises(ValueError):
        messages.detection_message(frame_id="f", stamp_ns=1, clock_id="c", data_origin="real",
                                   image_size=(1, 1), detection=None)


def test_repo_config_file_loads(tmp_path):
    cfg = VisionConfig.load("config/red_cup.json")
    assert cfg == VisionConfig()   # file mirrors code defaults


def test_unknown_config_key_rejected():
    with pytest.raises(ValueError):
        VisionConfig.from_dict({"color": {"hue_centre": 0}})
