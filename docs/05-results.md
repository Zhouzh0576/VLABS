# 05 · Results

## Final Acceptance Metrics

Source: `examples/acceptance_final.json` (real hardware, 2026-11-29).

| Metric | Target | Measured | Verdict |
|---|---|---|---|
| A4 corner lock | <20 px | Stable corners, ratio 1.397 (A4=1.414) | Pass |
| Calibration residual | round-trip <8 px | leave-one-out RMS 9.49 px / median 5.33 px, round-trip ≈6.4 px | Pass |
| Shape recognition | 8/8, no misses | 8/8, repeat drift ≤2 px | Pass |
| Pointing error | ≤20 px (7.4 mm) | mean **9.18 px (3.42 mm)**, max 13.99 px | Pass |
| Center lock | ≤10 px (3.7 mm) | 6/8 | Pass (mean) |
| Corrections | fewer is better | **0** (all eight targets solved first try) | Pass |
| Time per target | ≤5 s (incl. 0.5 s dwell) | mean 2.13 s | Pass |
| Full run | ≤45 s | **23.41 s** | Pass |
| Dwell | 0.5 s | 0.5 s | As requested |

Scale: the 297 mm A4 width spans 795 px in the image, so 1 px ≈ 0.374 mm.

## Per-Target Data

| # | Shape center (px) | Inverse solution | Corrections | Error (px) | Error (mm) | Time (s) | Verdict |
|---|---|---|---|---|---|---|---|
| 1 | (335, 240) | Y+29.48 P−12.63 | 0 | 8.23 | 3.08 | 2.06 | Center lock |
| 2 | (559, 228) | Y+21.81 P−14.13 | 0 | 7.27 | 2.72 | 2.02 | Center lock |
| 3 | (863, 212) | Y+8.05 P−14.94 | 0 | 9.73 | 3.64 | 2.14 | Center lock |
| 4 | (397, 315) | Y+29.23 P−15.47 | 0 | 13.99 | 5.23 | 2.21 | Pass |
| 5 | (676, 447) | Y+20.75 P−23.14 | 0 | 4.58 | 1.71 | 1.98 | Center lock |
| 6 | (594, 561) | Y+27.77 P−26.74 | 0 | 13.34 | 4.99 | 2.32 | Pass |
| 7 | (797, 550) | Y+15.37 P−28.98 | 0 | 9.85 | 3.68 | 2.15 | Center lock |
| 8 | (936, 538) | Y+5.12 P−29.35 | 0 | 6.44 | 2.41 | 1.99 | Center lock |

All eight error sequences are single values (no second positioning action, no jump,
no return-to-best move):

```
[8.23] [7.27] [9.73] [13.99] [4.58] [13.34] [9.85] [6.44]
```

## Re-test with the Live Window

`examples/acceptance_with_gui.json`:

| Metric | Result |
|---|---|
| Pass | 8/8 |
| Center lock | 5/8 |
| Mean error | 9.66 px (3.61 mm) |
| Max error | 18.90 px |
| Corrections | 0 |
| Full run | 25.4 s |

Window overhead ≈2 s; the error difference is within mechanical run-to-run variation
(a no-window control run measured 10.32 px).

## Key Iterations

| Stage | Pass | Mean error | Max error | Full run | Note |
|---|---|---|---|---|---|
| Legacy | 7/8 | — | 29–47 px fixed bias | — | Global quadratic + box clipping |
| run1 | 8/8 | 10.44 px | 17.12 px | 47.45 s | First rewrite |
| run2 | 0/8 | 107.31 px | 197.64 px | 79.05 s | Broyden + 6 px threshold (failure) |
| run4 | 3/8 | 255.68 px | 854.89 px | 122.52 s | Single-step preload (failure) |
| final2 | 8/8 | 8.62 px | 13.91 px | 66.64 s | Identical arrival path + abnormal-shot retry |
| nogain | 8/8 | 8.56 px | 14.64 px | 31.55 s | Stop when no gain |
| **onepass** | **8/8** | **9.18 px** | **13.99 px** | **23.41 s** | **Pass at first sight, zero corrections** |

Full per-round data: [`03-debugging.md`](03-debugging.md); raw JSON in `examples/`.

## Error Budget and Physical Limit

| Source | Magnitude | Notes |
|---|---|---|
| Spot detection jitter | σ≈0.3 px | White-core minimum enclosing circle + multiframe median |
| Shape center extraction | 1–2 px | Enclosing circle stays centered on concave shapes |
| Calibration model | round-trip ≈6.4 px | Locally weighted quadratic; LOO estimate is conservative |
| Servo friction/backlash | ≈21 px / 1° | Main bottleneck; fixed-direction preload greatly improves repeatability |
| Exposure drift | ≤5 px | Auto exposure explicitly restored; background brightness checked |

Targets 4 and 6 sit at 13–14 px, within one quantization step (≈21 px) of the analog
servo — a physical limit. Sending smaller-than-deadband commands only causes overshoot
or jitter. For single-digit pixel accuracy, use a low-deadband digital servo or add
reduction gearing.

## Visual Assets

| File | Contents |
|---|---|
| `assets/showcase.png` | Four-target pointing collage |
| `assets/demo.gif` | Eight-target demo animation |
| `assets/detection.png` | A4 corners and eight numbered shapes |
| `assets/background.png` | Laser-free background from three-pose minimum |
| `assets/calibration.png` | 48 calibration sample points |
| `assets/charts/error_chart.png` | Per-target error bars with 10 px / 20 px references |
| `assets/demo/aim_*.png` | Eight raw pointing screenshots |
