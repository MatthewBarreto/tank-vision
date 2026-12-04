"""Measure the camera focal length in pixels using the cup itself.

1. Measure the cup with a ruler (metres). Default --mode whole_cup: height
   INCLUDING the lid and the widest diameter (the lid rim). --mode red_region:
   the solid red area only.
2. Put the cup upright, facing the camera, at a tape-measured distance from the
   lens to the front of the cup (e.g. 0.50 m and 1.00 m). Save frames with S in
   run_live.py at the same resolution you will detect at.
3. Run, one --shot per frame:

    python3 scripts/calibrate_focal.py --red-height-m 0.095 --red-width-m 0.085 \\
        --shot captures/frame-a.png 0.50 --shot captures/frame-b.png 1.00

It prints fx/fy per shot and an object_model block to paste into the config.
If fx (from width) and fy (from height) disagree by more than ~10%, the red
height/width you measured are not what the camera sees: re-measure the red area.
"""
import argparse
import json
from pathlib import Path
import statistics
import sys

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tank_vision.config import VisionConfig  # noqa: E402
from tank_vision.detector import CupDetector  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config")
    p.add_argument("--mode", choices=("whole_cup", "red_region"), default="whole_cup")
    p.add_argument("--red-height-m", type=float, required=True, help="cup height (whole_cup) or red height")
    p.add_argument("--red-width-m", type=float, required=True)
    p.add_argument("--shot", nargs=2, action="append", metavar=("IMAGE", "DISTANCE_M"), required=True)
    a = p.parse_args()
    cfg = VisionConfig.load(a.config) if a.config else VisionConfig()
    # Keep lid growth (whole_cup) but switch every size gate off while calibrating.
    cfg = VisionConfig.from_dict({**cfg.to_dict(), "object_model": {
        "enabled": True, "mode": a.mode, "require_lid": False, "red_height_m": a.red_height_m,
        "red_width_m": a.red_width_m, "fx_px": 600.0, "size_tolerance": 1e6,
        "min_distance_m": 1e-6, "max_distance_m": 1e6}})
    det = CupDetector(cfg)
    fxs, fys = [], []
    for path, dist in a.shot:
        z = float(dist)
        frame = cv2.imread(path, cv2.IMREAD_COLOR)
        if frame is None:
            sys.exit(f"could not read {path}")
        r = det.detect(frame)
        b = r.best or (max(r.candidates, key=lambda c: c.area) if r.candidates else None)
        if b is None:
            print(f"{path}: no red region found; fix the colour range first")
            continue
        if b.touches_edge:
            print(f"{path}: WARNING box touches the frame edge, size is unreliable")
        fx, fy = b.w * z / a.red_width_m, b.h * z / a.red_height_m
        fxs.append(fx)
        fys.append(fy)
        if a.mode == "whole_cup" and b.lid_rows == 0:
            print(f"{path}: WARNING no white lid found above the red body; box is the red part only")
        print(f"{path}: Z={z:.2f} m  box={b.w}x{b.h}px (lid {b.lid_rows}px)  fx={fx:.0f}  fy={fy:.0f}  "
              f"fx/fy={fx / fy:.2f}  ({'ACCEPTED' if r.best is b else 'largest region, not accepted'})")
    if not fxs:
        sys.exit("no usable shots")
    fx, fy = statistics.median(fxs), statistics.median(fys)
    print(f"\nMedian fx={fx:.0f} px, fy={fy:.0f} px, disagreement {abs(fx / fy - 1) * 100:.0f}%")
    if abs(fx / fy - 1) > 0.10:
        print("WARNING: >10% disagreement. The measured red height/width probably do not match "
              "what the camera segments (logo, lid, printed pattern). Re-measure the red area.")
    print("\nPaste into your config:")
    print(json.dumps({"object_model": {"enabled": True, "mode": a.mode, "red_height_m": a.red_height_m,
                                       "red_width_m": a.red_width_m, "fx_px": round(fx, 1),
                                       "fy_px": round(fy, 1)}}, indent=2))


if __name__ == "__main__":
    main()
