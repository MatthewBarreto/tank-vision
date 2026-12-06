"""Runs the tank_vision pipeline on a background thread and keeps the latest
follow request for the control loop. Hit-scan events are counted and logged.
It also measures free floor ahead and how much the view is changing
(obstacles.py), which the autonomy uses to avoid walls and notice when stuck.

Imported only when the camera is used, so the drive code and tests do not need
OpenCV or Picamera2.
"""
from __future__ import annotations

import threading
import time


class VisionWorker:
    def __init__(self, config_path: str | None = None, width: int = 640, height: int = 480,
                 rotate180: bool = False, log=print, source=None, obstacle_cfg=None):
        self.config_path = config_path
        self.size = (width, height)
        self.rotate180 = rotate180
        self.log = log
        self._source = source          # optional replay source (tests / bench)
        self.obstacle_cfg = obstacle_cfg   # obstacles.ObstacleConfig or None for defaults
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.follow = None
        self.follow_t: float | None = None
        self.track_status = "off"
        self.hits = 0
        self.fps = 0.0
        self.locked = False          # confirmed target under the crosshair for hit_dwell_frames
        self.locked_t: float | None = None
        self.error: str | None = None
        self.env = None              # obstacles.ObstacleReport
        self.env_t: float | None = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="vision", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)

    def latest(self, now: float):
        with self._lock:
            age = None if self.follow_t is None else now - self.follow_t
            return self.follow, age

    def latest_env(self, now: float):
        """-> (ObstacleReport or None, age in s or None)"""
        with self._lock:
            age = None if self.env_t is None else now - self.env_t
            return self.env, age

    def is_locked(self, now: float, max_age_s: float = 0.3) -> bool:
        """Locked on a target right now (stale vision never counts)."""
        with self._lock:
            return self.locked and self.locked_t is not None and now - self.locked_t <= max_age_s

    def _run(self):
        try:
            from tank_vision.config import VisionConfig
            from tank_vision.detector import CupDetector
            from tank_vision.sources import PicameraSource
            from tank_vision.targeting import FollowController, HitScan, on_target
            from tank_vision.tracker import Tracker
            from .obstacles import FloorSensor, MotionMeter

            cfg = VisionConfig.load(self.config_path) if self.config_path else VisionConfig()
            detector, tracker = CupDetector(cfg), Tracker(cfg.tracker)
            follow, hitscan = FollowController(cfg.targeting), HitScan(cfg.targeting)
            floor = FloorSensor(self.obstacle_cfg)
            motion = MotionMeter(floor.cfg.motion_interval_s)
            source = self._source or PicameraSource(*self.size, rotate180=self.rotate180)
            started, frames, on_frames = time.monotonic(), 0, 0
            with source as it:
                for frame, _stamp, _meta in it:
                    if self._stop.is_set():
                        break
                    frames += 1
                    best = detector.detect(frame).best
                    track = tracker.update(None if best is None else (best.x, best.y, best.w, best.h))
                    size = (frame.shape[1], frame.shape[0])
                    now = time.monotonic()
                    cmd = follow.update(track, size)
                    hit = hitscan.update(track, size, now)
                    on = track.status == "confirmed" and track.box is not None and on_target(track.box, size, cfg.targeting)
                    on_frames = on_frames + 1 if on else 0
                    env = None
                    if frames % 2 == 0:          # every other frame is plenty at 20 Hz control
                        env = floor.measure(frame)
                        env.motion = motion.update(frame, now)
                    with self._lock:
                        self.locked = on_frames >= cfg.targeting.hit_dwell_frames
                        self.locked_t = now
                        self.follow, self.follow_t = cmd, now
                        if env is not None:
                            self.env, self.env_t = env, now
                        self.track_status = track.status
                        self.fps = frames / max(now - started, 1e-3)
                        if hit is not None:
                            self.hits += 1
                    if hit is not None:
                        self.log(f"HIT #{self.hits} track={hit.track_id} aim=({hit.aim_x:+.2f},{hit.aim_y:+.2f})")
        except Exception as e:  # camera missing, OpenCV missing, ...
            self.error = f"{type(e).__name__}: {e}"
            self.log(f"VISION STOPPED: {self.error}")
        finally:
            with self._lock:
                self.track_status = "off"
