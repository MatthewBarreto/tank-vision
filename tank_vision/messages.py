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
                                   "taper": detection.taper,
                                   "distance_m_uncalibrated_unless_fx_measured": detection.distance_m,
                                   "score_meaning": "heuristic shape score, uncalibrated"}
    if track is not None and track.track_id is not None:
        msg["track"] = {"id": track.track_id, "status": track.status, "hits": track.hits,
                        "misses": track.misses,
                        "box": None if track.box is None else [float(v) for v in track.box]}
    return msg


def follow_message(*, frame_id: str, stamp_ns: int, clock_id: str, data_origin: str, command) -> dict:
    """Normalised follow request. A ROS 2 node would map turn/forward onto
    geometry_msgs/Twist (angular.z = -turn * max_rate, linear.x = forward * max_speed)
    only after the controls owner sets real limits and a stop/timeout policy."""
    return {"schema": "tank-vision/follow-request-0.1",
            "header": {"frame_id": frame_id, "stamp_ns": int(stamp_ns), "clock_id": clock_id},
            "data_origin": data_origin, "mode": command.mode,
            "turn": round(command.turn, 4), "forward": round(command.forward, 4),
            "aim_error": None if command.aim_x is None else {"x": command.aim_x, "y": command.aim_y},
            "range_error_height_fraction": command.range_error,
            "units": "normalised -1..1 requests; not motor commands"}


def hit_message(*, frame_id: str, stamp_ns: int, clock_id: str, data_origin: str, event) -> dict:
    """Hit-scan event for the game owner to score. Carries the evidence, not damage."""
    return {"schema": "tank-vision/hitscan-0.1",
            "header": {"frame_id": frame_id, "stamp_ns": int(stamp_ns), "clock_id": clock_id},
            "data_origin": data_origin, "target_class": "red_target",
            "track_id": event.track_id, "aim_error": {"x": event.aim_x, "y": event.aim_y},
            "dwell_frames": event.dwell_frames, "box": list(event.box),
            "method": "crosshair inside confirmed track box (2D, no range or armor geometry)"}
