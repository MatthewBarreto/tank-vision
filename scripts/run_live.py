"""Live red cup detection on the Raspberry Pi camera (or a replay source).

    python3 scripts/run_live.py                      # Pi camera, windows on the Pi desktop
    python3 scripts/run_live.py --rotate180          # camera mounted upside down
    python3 scripts/run_live.py --headless --seconds 30 --jsonl out.jsonl
    python3 scripts/run_live.py --images saved/      # replay saved frames, no camera

Keys (window mode): Q quit, S save raw frame + masks to --save-dir, click = HSV patch sample.
Logging is rate-limited: state changes are printed immediately, otherwise once a second,
and each "no cup" line says WHICH rule rejected each red region.
"""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tank_vision import color, messages, overlay  # noqa: E402
from tank_vision.config import VisionConfig  # noqa: E402
from tank_vision.detector import CupDetector  # noqa: E402
from tank_vision.sources import ImageFolderSource, PicameraSource, VideoSource  # noqa: E402
from tank_vision.tracker import Tracker  # noqa: E402

WINDOW, MASK_WINDOW = "TANK VISION", "RED MASK"


class _NullCtx:
    def __init__(self, it): self.it = it
    def __enter__(self): return self.it
    def __exit__(self, *e): return False


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--rotate180", action="store_true")
    p.add_argument("--headless", action="store_true", help="no windows (e.g. over plain SSH)")
    p.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = until Q/Ctrl-C)")
    p.add_argument("--jsonl", help="append one detection message per frame to this file")
    p.add_argument("--save-dir", default="captures")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--images", help="replay a folder of saved frames instead of the camera")
    g.add_argument("--video", help="replay a video file instead of the camera")
    a = p.parse_args()

    cfg = VisionConfig.load(a.config) if a.config else VisionConfig()
    detector, tracker = CupDetector(cfg), Tracker(cfg.tracker)
    if a.images:
        source, origin = _NullCtx(ImageFolderSource(a.images)), "recorded"
    elif a.video:
        source, origin = _NullCtx(VideoSource(a.video)), "recorded"
    else:
        source, origin = PicameraSource(a.width, a.height, rotate180=a.rotate180), "live"
    clock_id = f"{origin}-{uuid.uuid4().hex[:8]}"
    save_dir = Path(a.save_dir)
    state = {"hsv": None}

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and state["hsv"] is not None:
            print("SAMPLE", color.sample_patch(state["hsv"], x, y), flush=True)

    if not a.headless:
        cv2.namedWindow(WINDOW)
        cv2.namedWindow(MASK_WINDOW)
        cv2.setMouseCallback(WINDOW, on_click)

    log = open(a.jsonl, "a", encoding="utf-8") if a.jsonl else None
    started, last_print, last_status, frames = time.monotonic(), 0.0, None, 0
    print(f"TANK VISION STARTED ({origin}). Config: {json.dumps(cfg.to_dict()['color'])}", flush=True)
    try:
        with source as frames_iter:
            for frame, stamp, meta in frames_iter:
                frames += 1
                result = detector.detect(frame)
                state["hsv"] = result.hsv
                best = result.best
                track = tracker.update(None if best is None else (best.x, best.y, best.w, best.h))
                if log:
                    msg = messages.detection_message(
                        frame_id=f"{clock_id}-{frames:06d}", stamp_ns=stamp, clock_id=clock_id,
                        data_origin=origin, image_size=(frame.shape[1], frame.shape[0]),
                        detection=best, track=track)
                    log.write(json.dumps(msg) + "\n")
                now = time.monotonic()
                if track.status != last_status or now - last_print >= 1.0:
                    fps = frames / max(now - started, 1e-3)
                    print(f"[{now - started:6.1f}s {fps:4.1f}fps] track={track.status:<9} "
                          f"{result.explain()}", flush=True)
                    last_print, last_status = now, track.status
                if not a.headless:
                    cv2.imshow(WINDOW, overlay.draw(frame, result, track))
                    cv2.imshow(MASK_WINDOW, result.mask)
                    key = cv2.waitKey(1) & 0xFF
                    if key == ord("q"):
                        break
                    if key == ord("s"):
                        save_dir.mkdir(parents=True, exist_ok=True)
                        stem = save_dir / f"frame-{int(time.time())}-{frames:05d}"
                        cv2.imwrite(f"{stem}.png", frame)  # PNG: lossless, keeps exact HSV
                        cv2.imwrite(f"{stem}_mask.png", result.mask)
                        print(f"SAVED {stem}.png", flush=True)
                if a.seconds and now - started >= a.seconds:
                    break
    except KeyboardInterrupt:
        print("Interrupted.")
    finally:
        if log:
            log.close()
        if not a.headless:
            cv2.destroyAllWindows()
        print(f"TANK VISION STOPPED after {frames} frames", flush=True)


if __name__ == "__main__":
    main()
