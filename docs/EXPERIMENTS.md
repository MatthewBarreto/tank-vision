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
