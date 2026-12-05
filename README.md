# Tank vision: red cup detection

Raspberry Pi 4 + Pi camera (OV5647) vision for the two-tank project: find a red
target (a red Starbucks cup now, the red opponent tank later), draw a bounding box,
track it, compute aim and follow requests, register hit-scan hits, and emit
messages shaped for a future ROS 2 node.

Status as of 2026-12-04: **software tests pass on a laptop with synthetic
images only. Nothing in this repository has been verified on the Pi camera yet.**
See [docs/REVIEW.md](docs/REVIEW.md) for the engineering review and
[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) for the hardware log.

## Layout

| Path | Purpose |
| --- | --- |
| `tank_vision/config.py` | Typed thresholds, loadable from `config/red_cup.json` |
| `tank_vision/color.py` | HSV mask with correct red hue wrap-around; patch sampling |
| `tank_vision/shape.py` | Contour metrics and cup-shape rules, with rejection reasons |
| `tank_vision/detector.py` | Colour + shape into a ranked result per frame |
| `tank_vision/tracker.py` | Single-target tracker: tentative, confirmed, coasting |
| `scripts/calibrate_focal.py` | Focal length (px) from cup frames at known distances |
| `tank_vision/targeting.py` | Aim error, follow requests (turn/forward), hit scan |
| `tank_vision/messages.py` | JSON messages mirroring `vision_msgs/Detection2D` |
| `tank_vision/sources.py` | Picamera2, saved-image and video frame sources |
| `scripts/run_live.py` | Live camera or replay loop with windows, logging, frame saving |
| `scripts/diagnose.py` | Explain, per contour, why a saved frame did or did not detect |
| `legacy/red_cup_v0.py` | The original script, unchanged, for comparison |
| `tests/` | pytest suite with synthetic scenes |

## Driving the tank

Motor control, autonomy and the phone controller live in [`tank-control/`](tank-control/README.md).

## Laptop: run the tests

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install numpy opencv-python-headless pytest
python -m pytest
```

## Raspberry Pi: run live

```sh
sudo apt install python3-picamera2 python3-opencv python3-numpy
cd ~/tank-vision
python3 scripts/run_live.py                  # windows on the Pi desktop / VNC
python3 scripts/run_live.py --rotate180      # if the image is upside down
python3 scripts/run_live.py --headless --seconds 30 --jsonl run.jsonl
```

In the window: click the cup to print a 5x5 HSV patch sample, press **S** to save
the raw frame (PNG) and mask into `captures/`, **Q** to quit.

## Targeting and hit scan

`run_live.py` draws a crosshair at the reticle (`targeting.reticle_x/y`, default
image centre). Each frame it computes a **follow request**: `turn` steers the
target toward the crosshair, `forward` keeps the target's box at
`follow_height_fraction` of the frame height. Values are normalised -1..1 and are
printed and logged only; **nothing is sent to motors**. Wiring them to the drive
belongs to the controls path with its own limits and stop behaviour.

A **hit** registers when a *confirmed* (not tentative, not coasting) target stays
under the crosshair for `hit_dwell_frames` frames, then `hit_cooldown_s` blocks
the next one. It prints `HIT #n` and logs a `tank-vision/hitscan-0.1` message.

Profiles: `config/red_cup.json` (upright cup, taller than wide) and
`config/red_tank.json` (tank, wider than tall). Use `--config config/red_tank.json`
for the tank. Both are untuned starting points.

## Make the cup the only thing it hits (size model)

Colour and aspect alone accept any red thing of roughly the right shape. The
object model adds the cup's real size: with a measured focal length, the box
width and height must imply the same distance, and that distance must be
plausible (0.15-4 m). Hits come only from confirmed tracks, and tracks only
confirm from detections that pass this check.

1. Measure the whole cup with the lid on: height including the lid, and the lid
   rim diameter (metres). The detector grows the red box upward over the white
   lid, and a red blob with no white lid above it is rejected (`require_lid`).
2. Save frames at tape-measured distances, then run
   `python3 scripts/calibrate_focal.py --red-height-m CUP_H --red-width-m LID_D --shot frame.png 0.50 ...`
3. Paste the printed `object_model` block into `config/red_cup.json`.

Until then `object_model.enabled` is false.

## Tune offline from saved frames

```sh
python3 scripts/diagnose.py captures/*.png --config config/red_cup.json
```

Each red region is listed with area, aspect, extent, solidity and the rule that
rejected it, and `diag/` gets the raw mask, cleaned mask and overlay images.
