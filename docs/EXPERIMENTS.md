# Experiment log

Record every hardware run here: date, commit, Pi OS / Python / OpenCV versions,
lighting, distance, config used, what was observed, and saved frame names.
Label each result as synthetic, recorded or live.

| Date | Origin | Commit | Setup | Result | Evidence |
| --- | --- | --- | --- | --- | --- |
| 2026-12-04 | live | (pre-repo script) | Starbucks red cup, indoor | Click-sampling on cup reads H=178-179, S=255, V=169-170. Detector mostly prints NO CUP SHAPE. | Reported in chat; no saved frames |
| 2026-12-04 | synthetic | initial commit | Generated shaded cup, H=178, S=255, V 70-170, specular stripe | Legacy v0 rejects it (cup splits into strips with aspect > 3.5). New detector finds it with full box. | tests/test_detector.py |
| _next_ | live | | Same cup, run_live.py, press S at several distances | | captures/*.png + diagnose output |
| 2026-12-04 | synthetic | targeting commit | Generated red tank moving to crosshair | Confirms on frame 3, turns toward target, exactly one hit after dwell; cooldown blocks repeats. No motors involved. | tests/test_engagement.py |
| 2026-12-04 | live | 2e31a5c (run_live.py, red_cup.json defaults) | Pi `matt-rasp01`, 640x480, indoor, red Christmas Starbucks cup | 31.7 fps. Click sample on cup: H=176, S=253-255, V=136-139. Mask also picked up skin and brown doors. Cup region ~55x37 px (h/w 0.65-0.75) rejected as `too_wide` for many seconds; two brief ACCEPTs (40x34, 59x52) never confirmed. 0 hits. | Terminal log pasted in chat; no saved frames |
| 2026-12-04 | change | (next commit) | Response to the run above | Color window narrowed to H 173-179 + 0-1, S >= 180, V >= 60. Cup min_aspect lowered 0.8 -> 0.55. Click-to-suggest range added. Needs a re-run on the Pi. | tests/test_color.py, tests/test_shape.py |
| 2026-12-04 | change | (next commit) | Size model request | Pinhole size-consistency, distance and truncation gates added (disabled until the red region size and fx are measured). | tests/test_object_model.py |
| 2026-12-04 | change | (next commit) | Whole-cup size model | Box grows over the white lid (contrast-gated); no_lid rejection; calibrate_focal.py uses the grown box. Waiting on cup height with lid and lid diameter. | tests/test_object_model.py |
