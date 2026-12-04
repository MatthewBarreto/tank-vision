"""Offline diagnosis: why is (or isn't) the cup detected in a saved frame?

    python3 scripts/diagnose.py frame.jpg [more.jpg ...] [--config config/red_cup.json] [--out diag/]

Prints every contour with its measurements and the rules it failed, and writes
<name>_mask.png and <name>_overlay.png. Run this on frames saved by
scripts/run_live.py (press S) to tune thresholds without the camera attached.
"""
import argparse
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tank_vision import color, overlay  # noqa: E402
from tank_vision.config import VisionConfig  # noqa: E402
from tank_vision.detector import CupDetector  # noqa: E402


def hue_histogram(hsv, mask_raw):
    """Where are the reddish-ish pixels in hue? Helps choose hue_center/tolerance."""
    sat = hsv[:, :, 1] >= 80
    hues = hsv[:, :, 0][sat]
    if hues.size == 0:
        return "no saturated pixels"
    counts = np.bincount(hues, minlength=180)
    red = np.concatenate([counts[160:180], counts[0:21]])
    labels = list(range(160, 180)) + list(range(0, 21))
    top = sorted(zip(red, labels), reverse=True)[:6]
    return ", ".join(f"H{h}:{n}" for n, h in top if n)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("images", nargs="+")
    p.add_argument("--config")
    p.add_argument("--out", default="diag")
    a = p.parse_args()
    cfg = VisionConfig.load(a.config) if a.config else VisionConfig()
    det = CupDetector(cfg)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for path in a.images:
        frame = cv2.imread(path, cv2.IMREAD_COLOR)
        if frame is None:
            print(f"{path}: could not read")
            continue
        result = det.detect(frame)
        raw = color.threshold(result.hsv, cfg.color)
        print(f"\n== {path}  {frame.shape[1]}x{frame.shape[0]}")
        print(f"   raw mask pixels={int((raw > 0).sum())}  cleaned={int((result.mask > 0).sum())}")
        print(f"   saturated red-ish hues (H:count): {hue_histogram(result.hsv, raw)}")
        print(f"   result: {'FOUND' if result.found else 'NOT FOUND'}")
        for c in result.candidates[:10]:
            print("   ", c.summary())
        stem = Path(path).stem
        cv2.imwrite(str(out / f"{stem}_mask_raw.png"), raw)
        cv2.imwrite(str(out / f"{stem}_mask.png"), result.mask)
        cv2.imwrite(str(out / f"{stem}_overlay.png"), overlay.draw(frame, result))
    print(f"\nDebug images written to {out.resolve()}")


if __name__ == "__main__":
    main()
