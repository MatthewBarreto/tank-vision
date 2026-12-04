"""Plain-dict messages shaped like ROS 2 vision_msgs/Detection2D.

No ROS dependency here: a future ROS 2 node only has to copy these fields into
vision_msgs.msg.Detection2D (bbox.center.position.x/y, bbox.size_x/size_y,
results[0].hypothesis.class_id/score) and std_msgs/Header. Keeping the
conversion in one place means the detector stays testable without ROS.
"""
from __future__ import annotations

from .shape import ShapeResult
from .tracker import TrackState

SCHEMA = "tank-vision/detection2d-0.1"
CLASS_ID = "red_cup_candidate"  # a colour+shape candidate, not an identified Starbucks cup


def detection_message(*, frame_id: str, stamp_ns: int, clock_id: str, data_origin: str,
                      image_size: tuple[int, int], detection: ShapeResult | None,
                      track: TrackState | None = None) -> dict:
    if data_origin not in ("synthetic", "recorded", "live"):
        raise ValueError("data_origin must be synthetic, recorded or live")
    msg = {
        "schema": SCHEMA,
        "header": {"frame_id": frame_id, "stamp_ns": int(stamp_ns), "clock_id": clock_id},
        "data_origin": data_origin,
        "image_size": {"width": int(image_size[0]), "height": int(image_size[1])},
        "detected": detection is not None,
        "bbox": None,
        "results": [],
        "track": None,
        "quality_evidence": None,
    }
    if detection is not None:
        cx, cy = detection.center
        msg["bbox"] = {"center": {"x": cx, "y": cy, "theta": 0.0},
                       "size_x": float(detection.w), "size_y": float(detection.h)}
        # score is a shape-closeness heuristic, NOT a calibrated probability.
        msg["results"] = [{"class_id": CLASS_ID, "score": round(detection.score, 4)}]
        msg["quality_evidence"] = {"area_px": detection.area, "aspect": detection.aspect,
                                   "extent": detection.extent, "solidity": detection.solidity,
                                   "touches_edge": detection.touches_edge,
                                   "score_meaning": "heuristic shape score, uncalibrated"}
    if track is not None and track.track_id is not None:
        msg["track"] = {"id": track.track_id, "status": track.status, "hits": track.hits,
                        "misses": track.misses,
                        "box": None if track.box is None else [float(v) for v in track.box]}
    return msg
