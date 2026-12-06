"""Live check of the camera wall sensing (no motors). Run on the Pi:

    python3 tank-control/check_floor.py              # prints free space + motion 4x a second
    python3 tank-control/check_floor.py --save /tmp/floor.jpg   # also save a picture every second

Read it like this: L / C / R = how much open floor the camera sees on the
left / centre / right, 0.00 (blocked right in front) .. 1.00 (open to the
horizon). AUTO turns away when C drops below `block_free` (0.30) and drives on
once it is above `clear_free` (0.50). `motion` should be under ~1.5 with the
tank still, and well above it when you push the tank by hand.

In the saved picture, green = what the sensor thinks is floor, the yellow line
is the horizon cut-off (rows above it are ignored).
"""
import argparse
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from raspberry_pi.obstacles import FloorSensor, MotionMeter, ObstacleConfig  # noqa: E402
from tank_vision.sources import PicameraSource  # noqa: E402


def overlay(frame, sensor):
    mask = sensor.floor_mask(frame)
    h, w = frame.shape[:2]
    top = int(h * sensor.cfg.horizon_frac)
    big = cv2.resize(mask.astype(np.uint8), (w, h - top), interpolation=cv2.INTER_NEAREST)
    out = frame.copy()
    green = out[top:].copy()
    green[big > 0] = (0, 200, 0)
    out[top:] = cv2.addWeighted(out[top:], 0.6, green, 0.4, 0)
    cv2.line(out, (0, top), (w, top), (0, 220, 255), 2)
    for x in (w // 3, 2 * w // 3):
        cv2.line(out, (x, top), (x, h), (255, 255, 255), 1)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--save", help="save an overlay picture here every second")
    p.add_argument("--rotate180", action="store_true")
    p.add_argument("--horizon", type=float, default=ObstacleConfig.horizon_frac)
    p.add_argument("--tol", type=float, default=ObstacleConfig.color_tol)
    a = p.parse_args()
    sensor = FloorSensor(ObstacleConfig(horizon_frac=a.horizon, color_tol=a.tol))
    motion = MotionMeter()
    last_print = last_save = 0.0
    with PicameraSource(640, 480, rotate180=a.rotate180) as frames:
        for frame, _, _ in frames:
            now = time.monotonic()
            r = sensor.measure(frame)
            m = motion.update(frame, now)
            if now - last_print > 0.25:
                ms = "  --" if m is None else f"{m:5.1f}"
                print(f"L {r.left:4.2f}  C {r.centre:4.2f}  R {r.right:4.2f}  motion {ms}", flush=True)
                last_print = now
            if a.save and now - last_save > 1.0:
                cv2.imwrite(a.save, overlay(frame, sensor))
                last_save = now


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
