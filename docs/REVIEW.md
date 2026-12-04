# Engineering review: red cup detection (2026-12-04)

Reviewer: Claude, at Matt's request. Scope: the pasted red cup script (saved as
`legacy/red_cup_v0.py`), the vision-related parts of the `tank-vision-dec1`
package (`vision/pi-camera-bench/*`, `local-software-backup/tankfight/vision.py`
and its tests, `shared/interface-v0.1.txt`, `docs/WEEKEND-ASSIGNMENTS.md`,
`AGENTS.md`, root READMEs, the latest bench image `latest.jpg`). Non-vision
areas (mobile app, Pico firmware, chassis CAD, commissioning) were skimmed
for structure only.

Nothing here was run on the Pi. "Verified" below means "a test on a laptop
with synthetic images passed", never "works on the robot".

## 1. What exists today

### Completed (evidence exists)
- Pi camera capture through Picamera2 at 640x480 runs, and the click-to-sample
  tool reads the cup at H=178-179, S=255, V=169-170 (Matt's live report).
- The team's ArUco bench tool (`camera_test.py`) and pose core (`tankfight/vision.py`)
  exist with 11 + 5 unit tests reported passing on Windows. A real Pi capture was
  attempted: `latest.jpg` shows the run reporting `lost`.

### Not working
- Red cup detection: mostly prints `NO CUP SHAPE` (Section 3).

### Proposed (this repository, software-tested only)
- Modular detector, tracker, targeting/follow, hit scan, ROS-shaped messages,
  diagnosis tool, 59 pytest tests, CI. All of it needs hardware runs before it counts as working.

## 2. Current architecture

The legacy script is one file running a loop:
`Picamera2 frame (BGR) -> HSV -> two inRange masks OR'd -> close 7x7 -> open 7x7
-> external contours -> hard gates (area, h/w aspect, extent, solidity) -> pick
largest area -> draw + print every frame`.

Camera I/O, thresholds, the decision logic and the UI all live in `main()`, and
the thresholds are module globals. So nothing can be tested without the camera,
and a rejection prints no reason.

Separately, the team's planned vision path is different: ArUco markers
(DICT_4X4_50, IDs 20/21) on each tank and PnP pose estimation against measured
calibration, producing the `POSE OBSERVATION` event in `shared/interface-v0.1.txt`.
The cup detector produces a 2D box only, with no pose. Decide whether the cup is a
stand-in target for bring-up and tracking practice or a real game target, because
that sets how much more effort it deserves (Section 7).

## 3. Why it prints "NO CUP SHAPE"

Ranked by likelihood. 3.1 and 3.2 can each fully explain the symptom.

### 3.1 The file being run may not be this code
The run command is `python3 yellow_detection.py`, but the code is a red cup
detector. If `yellow_detection.py` on the Pi is an older yellow version, or the
edits were saved under another name, nothing in this review matters until that
is fixed. **Check first:** `grep -n "lower_red2" ~/tank-vision-dec1/vision/yellow_detection.py`.

### 3.2 The tuned red range is too narrow, so the cup breaks into strips
`mask2` covers H 174-180 only when **S >= 180 and 120 <= V <= 220**. A single
pixel on the lit face read S=255, V=170, but a curved glossy cup is not one
colour:
- the side turned away from the light drops below V=120,
- the specular highlight is bright (V > 220) and desaturated (S < 180),
- edges lose saturation.

Those pixels fall out of `mask2`. `mask1` (H 0-20) does not rescue them because
their hue is 174-179. The mask then contains a few **tall, narrow vertical
strips** instead of one cup. A strip 30 px wide and 200 px tall has
h/w = 6.7, above `MAX_ASPECT_RATIO = 3.5`, so every piece is rejected.

A synthetic reproduction in `tests/test_detector.py::test_legacy_fails_on_shaded_cup_reproducing_no_cup_shape`
shows exactly this: legacy contours measured aspect 5.3 and 7.4 and nothing
passed. This is consistent with the symptom but is synthetic evidence. The
quick live check: watch the `RED COLOR MASK` window. If the cup shows as
stripes, holes or a sliver, this is the cause.

### 3.3 Morphology order and size
`CLOSE 7x7` then `OPEN 7x7` with a square kernel: open runs last and erodes away
anything thinner than 7 px, including the bridges close just made. The new code
opens with a small 3x3 ellipse (drop speckle) and then closes with 9x9 (bridge
logo and highlight gaps).

### 3.4 Shape gates are tight for a real cup
`MIN_ASPECT_RATIO = 1.0` rejects the cup when it is partly cropped, close to
the camera, or seen from above (box gets wider). `MIN_AREA = 1200` px is fixed
and does not scale with resolution.

### Ruled out
- **Channel order.** Picamera2's `RGB888` stores bytes as B,G,R (confirmed in
  the Picamera2 source: `RGB888` is encoded as `"BGR"`), so `COLOR_BGR2HSV` is
  correct. The cup also samples as red, which it would not if R and B were swapped
  (it would read near H=120).
- **Hue upper bound 180.** OpenCV 8-bit hue tops out at 179, so 180 is harmless.

## 4. Other bugs and weaknesses in the legacy script

1. **No rejection reasons.** `NO CUP SHAPE` hides which rule failed. Fixed:
   every contour carries a `reasons` list; logs print the top three.
2. **Prints every frame** (~30 lines/s), flooding SSH and slowing the loop.
   Fixed: print on state change or once per second.
3. **`mask1` is very broad** (H 0-20, S >= 70, V >= 45): orange, brown, wood,
   skin and cardboard all pass. That merges the cup with nearby clutter, causing
   `too_wide` or `low_extent` rejections and false positives. Fixed: one symmetric
   window around the red wrap point (H 169-179 and 0-9, S >= 100, V >= 50).
4. **Single-pixel sampling** is noisy and a naive mean of hue 179 and 1 is cyan.
   Fixed: 5x5 patch with circular hue mean and S/V ranges.
5. **Largest area wins.** Any big red object beats the cup. Fixed: rank accepted
   candidates by a shape score first.
6. **No temporal filtering.** One noisy frame produces a detection; one missed
   frame drops it. Fixed: tracker needs 3 consecutive hits, coasts 5 misses.
7. **Global state** (`current_hsv`) shared with the mouse callback. Replaced by a
   small state dict in the runner; the library has no globals.
8. **No auto-exposure settle time.** First frames have unstable colour.
   `PicameraSource` waits 1 s after start.
9. **Camera orientation.** `latest.jpg` from the ArUco bench run is upside down
   and out of focus, and the markers are cut off at the frame edge (why it read
   `lost`). `--rotate180` applies a libcamera flip.
10. **`camera.close()` never called**; a crash can leave the camera busy.
    `PicameraSource` closes it.
11. **Will crash over plain SSH** (`cv2.imshow` needs a display). `--headless`.

## 5. HSV segmentation assessment

HSV thresholding is a reasonable first stage for a saturated red object on a
controlled background. Its limits:
- Hue is unstable at low saturation and low value, so S and V floors are needed.
- Auto white balance and auto exposure shift colours as the scene changes. When
  the setup is stable, consider fixing exposure and colour gains (`AeEnable`,
  `AwbEnable`, `ColourGains` controls) and re-sampling.
- Saturation clipping at S=255 means the sensor is saturating that channel; the
  measured value is a floor, not the true colour.

Recommended tuning procedure: save 10-20 PNG frames (press S) at the distances
and lighting you expect, including frames **without** the cup, then run
`scripts/diagnose.py` on all of them. It prints a hue histogram and per-contour
reasons. Adjust `config/red_cup.json` until every cup frame is `FOUND` and every
empty frame is `NOT FOUND`. Commit the frames you used as test fixtures.

## 6. Contour-based shape recognition and false positives

Colour plus aspect, extent and solidity can say "a red, roughly cup-shaped
region". It cannot say "a Starbucks cup". Any red mug, red bottle or red box
of similar proportions will pass, and the logo or lid will not help because they
are not red. Ways to reduce false positives, in order of effort:

1. **Temporal confirmation** (done: tracker).
2. **Region of interest and size prior.** If the cup stands on the floor at a
   known range, its image height and bottom-edge row are constrained. Reject
   boxes outside that band.
3. **Cup-specific cues.** Taper (top width > bottom width), white lid region
   directly above the red body, white logo inside the body. Each is cheap to test
   on the mask.
4. **A fiducial.** If the target only needs to be reliably identified, an ArUco
   marker on the cup is far more reliable than colour, and the team's
   `tankfight/vision.py` already does marker detection and pose.
5. **A small learned detector** (for example a quantized MobileNet-SSD or YOLO
   nano on the Pi). Only worth it if the cup must be found in clutter without a
   marker, and it needs a labelled dataset.

## 7. Proposed incremental plan

Each step is small, testable and ends with a recorded hardware result.

1. **Confirm which file runs** (3.1). Run the legacy script once more with the
   mask window visible and save a screenshot of the mask.
2. **Run `scripts/run_live.py` on the Pi** with defaults. Save frames with S at
   0.5, 1 and 2 m and without the cup. Record in `docs/EXPERIMENTS.md`.
3. **Tune offline** with `scripts/diagnose.py`; commit the frames as fixtures and
   add a test that runs the detector over them.
4. **Tracking metrics**: run 60 s headless with `--jsonl` while moving the cup;
   count confirmed frames, ID switches and false confirmations.
5. **Add cup-specific cues** only if step 4 shows false positives.
6. **ROS 2 node** (Section 8).

## 8. Path to ROS 2

The library is ROS-free on purpose so it stays testable. A later `tank_vision_ros`
package would be a thin node:
- subscribe to `sensor_msgs/Image` from `camera_ros` (libcamera-based), or own the
  Picamera2 capture and publish the image itself;
- call `CupDetector.detect()` and `Tracker.update()`;
- publish `vision_msgs/Detection2DArray` on `/tank_N/cup_detections`, copying the
  fields from `messages.detection_message()` (`bbox.center`, `size_x`, `size_y`,
  `results[].hypothesis.class_id/score`), with `header.stamp` from the sensor
  timestamp;
- expose `config/red_cup.json` values as ROS parameters.

Check your target ROS 2 distribution and Pi OS combination before building: ROS 2
binaries target Ubuntu, so on a Pi this usually means Ubuntu Server or a container.

## 9. Addendum: targeting and hit scan (added later on 2026-12-04)

Matt's end goal: track and follow a red opponent tank and register a hit scan
when it is seen. The cup is the stand-in target. Added in `tank_vision/targeting.py`,
software-tested only:

- **Aim error**: target centre minus crosshair, normalised to about +-1.
- **Follow controller**: proportional turn toward the target; forward/back to hold
  the target's box height at a set fraction of the frame (an uncalibrated range
  proxy). It turns in place when badly off-axis, holds still while the track is
  coasting (stale data), and stops when there is no confirmed track. Outputs are
  requests, not motor commands.
- **Hit scan**: crosshair inside the confirmed track's box (shrunk by a margin)
  for N consecutive frames, then a cooldown. Tentative and coasting tracks can
  never score, so a one-frame false detection cannot produce a hit.

Engineering notes:
1. **The cup and the tank need different shape rules.** A tank seen from the side
   is wider than tall, so the cup profile rejects it as `too_wide`. Hence the
   separate `config/red_tank.json`. Re-tune both on real frames.
2. **Colour alone is a weak identity for a game hit.** Anything red in the arena
   (clothing, cones, the other team's gear) can be tracked and "hit". Before
   hits count in a match, consider an ArUco marker on the target tank. The team's
   `tankfight/vision.py` already detects markers and estimates pose, which would
   also give real range and armor-face angle for Herver's scoring.
3. **Reticle vs gun alignment.** The crosshair defaults to image centre. If the
   gun or barrel is offset from the camera, measure where it actually points at
   engagement range and set `reticle_x/y`.
4. **Loop latency matters for following.** At ~10-30 fps on a Pi 4 the controller
   gains need tuning on the robot, starting low, with the tank lifted or on a
   tether. The tank's motors are covered by the team's electrical hold; follow
   output should not be connected to motors until Andrew clears that.
5. **Scoring belongs to the game module.** The hit event carries evidence
   (track id, aim error, dwell, box) so Herver's resolver can decide damage.

## 10. Addendum: physical size model

Matt asked that the cup be the only thing that can be hit. Added
`ObjectModelConfig` and `shape.apply_object_model`: a pinhole size-consistency
check (distance implied by box height must match distance implied by box width
within 30%), a distance range, a truncation guard, and an optional taper check
(top/bottom width). It is disabled until the real red-region size and focal
length are measured, because the Pi run showed the cup's red region is about
0.67 tall-to-wide, unlike a whole cup (~1.5). Using whole-cup dimensions would
reject the real cup.

Limits: a red object with the same proportions at a plausible distance still
passes (for example a red can turned sideways). The size check removes most
clutter; uniqueness still needs a marker or a learned detector (Section 6).

Update: Matt chose whole-cup dimensions (with lid). Default mode is now
`whole_cup`: the red box is grown over a white lid above it, but only rows where
the strips beside the box are NOT white, so the box cannot grow into a white wall.
A lid is required by default, which is itself a strong cup cue. Limitation: in
front of a plain white wall the lid is invisible to this test and the cup is
rejected unless `require_lid` is turned off.

## 11. Repository practices

- Commit small slices: one behaviour change plus its test per commit.
- Keep thresholds in `config/red_cup.json`, never edited inline.
- Every hardware claim gets a row in `docs/EXPERIMENTS.md` with saved frames.
- CI (`.github/workflows/tests.yml`) runs the tests on Python 3.11 (Pi OS
  Bookworm) and 3.13 on every push.
