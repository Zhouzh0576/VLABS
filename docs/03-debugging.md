# 03 · Debugging Log

This system was not written in one shot. This section records the full path from
analyzing the inherited implementation to final convergence, including several
spectacular failures. **Failed data is kept as-is**, because each failure explains
a design decision.

## 1. Structural Defects of the Legacy Implementation

The inherited code used color-threshold spot detection + global quadratic
calibration + Newton inversion + closed-loop correction: 7/8 success, with a fixed
29–47 px bias at corner targets. Module-by-module review found:

| # | Legacy behavior | Root problem |
|---|---|---|
| 1 | Hue/saturation threshold + `EXTRA_EXCLUDE=[(594,562)]` to hardcode-exclude a pink square | Breaks on any random target sheet; red reflections and desk surfaces are also detected as laser |
| 2 | Three-position voting + occlusion exceptions + `candidates[:8]` truncation | Laser covering a shape causes misses; false positives squeeze out real targets |
| 3 | Global quadratic fit, outliers removed until only 12 points remain, residual 25.6/20.9 px | Whole-sheet underfitting |
| 4 | `solve()` ends with `clamp_to_box()` clamping the solution to the sampled range | **Fixed 29–47 px corner bias**, the true cause of "target 4 is always off" |
| 5 | Closed-loop Jacobian taken from that underfitted model | Correction direction itself is biased |
| 6 | `move(home, target)` plans an S-curve from a fixed home every time | Actual start is the previous target; interpolated trajectory is wrong |
| 7 | Fixed sleeps for settling + prediction-gate state machine | Long moves are read while still in motion; the chain diverges |

Two environment-level issues as well: `cv2.imwrite` silently fails with Chinese paths
on Windows; `CAP_PROP_AUTO_EXPOSURE=0.25` switches this UVC camera to a very dark manual
exposure and **persists across processes** (frame brightness 132 → 1.7, first
background set completely black).

## 2. Real-Hardware Acceptance Runs

| Run | Key change | Pass | Mean error | Max error | Per target | Full run | Corrections |
|---|---|---|---|---|---|---|---|
| run1 | First version: background subtraction + local map, 20 px threshold | 8/8 | 10.44 px | 17.12 px | 4.90 s | 47.45 s | 1.0 |
| run2 | Tightened to 6 px + Broyden online Jacobian + shorter waits | **0/8** | 107.31 px | 197.64 px | 8.87 s | 79.05 s | 6.0 |
| run3 | Removed Broyden, added settling criterion | 7/8 | 10.33 px | 22.41 px | 6.68 s | 61.66 s | 3.75 |
| run4 | One-sided approach (preload via single-step jump) | **3/8** | 255.68 px | **854.89 px** | 8.40 s | 122.52 s | 4.5 |
| run5 | Preload changed to full trajectory + false-spot guard | 6/8 | 63.41 px | 228.92 px | 7.32 s | 66.64 s | 3.12 |
| final | Recalibrated (calibration and pointing use same arrival path) | 7/8 | 26.32 px | 145.48 px | 6.38 s | 121.44 s | 1.12 |
| final2 | Re-approach from work center on abnormal first shot | 8/8 | 8.62 px | 13.91 px | 6.03 s | 66.64 s | 1.25 |
| verify | Red-halo constraint + 40 px jump guard | 8/8 | 8.19 px | 15.04 px | 3.79 s | 34.57 s | 1.0 |
| nogain | Stop when a correction yields no gain | 8/8 | 8.56 px | 14.64 px | 2.58 s | 31.55 s | 0.38 |
| **onepass (shipping)** | **Pass at first sight, zero corrections** | **8/8** | **9.18 px** | **13.99 px** | **2.13 s** | **23.41 s** | **0** |

## 3. Three Representative Failures

### run2: Over-tightened threshold + wrong Jacobian update → 0/8

Tightened the convergence target from 20 px to 6 px while adding Broyden online
Jacobian updates from measured displacement and shortening waits. Everything diverged,
mean error 107 px.
Root cause: a servo with backlash violates the Broyden assumption — the measured
displacement includes reverse lash and biases the derivative; the 6 px threshold then
demands repeated sub-deadband commands and makes things worse.
**Conclusion**: never update the Jacobian from measured displacement; use the fixed
local model derivative and return the threshold to a sensible range.

### run4: Preload via single-step jump → 854 px max error

After changing calibration to "preload 2° from a fixed direction, then return", the
preload used a single-step jump plus a fixed 0.1 s sleep. Over a 20° span the servo was
still moving when the next segment began, so the final position was completely wrong —
the same commanded angle produced spots 200 px apart.
**Conclusion**: the preload must also be a full S-curve, with duration solved
analytically from `VMAX/AMAX`, never a fixed sleep.

### ship2: White desk reflected as laser → 251 px first-shot error

Spot detection locked onto a white desk reflection at the lower left of the frame,
error 251 px, and a re-approach could not shake it loose. The "white core" criterion
only checked "brighter than background + saturated across channels", which desk
reflection also satisfied.
**Conclusion**: add a physical constraint — a genuine laser core must have a red
scattering halo nearby (`R − max(G,B) > 22`, dilated 21×21 over the candidate).
The phenomenon disappeared afterwards.

## 4. Environment and Tooling Pitfalls

| Pitfall | Symptom | Fix |
|---|---|---|
| Chinese paths | `cv2.imwrite` silently returns False; all screenshots lost | Use `io_u.imwrite` (`imencode` + binary write) |
| Camera exposure | `AUTO_EXPOSURE=0.25` drops brightness 132 → 1.7 and persists across processes | Explicitly set 0.75; validate background brightness |
| Axis swap | PA0=pitch, PA1=yaw physically, opposite to firmware variable names | Apply one software swap in `_write()` |
| Backlash | Same angle differs by 22 px forward vs reverse; small commands cannot move it | Fixed-direction 2° preload; identical arrival path for calibration and pointing |
| OpenCV GUI | OpenCV 5.1.0 has no highgui; `cv2.imshow` raises `function is not implemented` | Window built with tkinter + Pillow |
| Tcl thread | Tk created in a worker thread → `Tcl_AsyncDelete: async handler deleted by the wrong thread` on exit | Create and pump Tk on the main thread |
| Duplicate frames | Settling criterion compares the same cached frame, falsely declaring stillness; error 9.2 → 11 px | Frame sequence number ensures `read()` returns a new frame |
| Over-correction | At 10.7 px, one more correction jumps to 35 px; "locked, then drifted" | Pass-at-first-sight; no correction at ≤20 px |

## 5. Key Trade-offs

### Why no closed-loop fine lock in the end?

Extracting the **first-solution** errors from the `nogain` run:

```
8.18 / 6.77 / 4.81 / 13.31 / 2.58 / 13.83 / 10.04 / 6.61
mean 8.27 px, all ≤20 px
```

After correction the mean became 8.56 px, with targets 4, 6 and 7 all worse.
On this 1° deadband servo, a 10–15 px error resolves to a command smaller than one
step; correction is "motion for nothing" and visually reads as "lock, then drift."
Hence **pass-at-first-sight**: first solution ≤20 px locks immediately, and 10 px is
only a reporting statistic.

### Which time can be compressed?

Measured results of compression attempts:

| Change | Result |
|---|---|
| Dwell 3 s → 0.5 s | Saves 20 s, no accuracy loss ✅ |
| Merge preload + return into one continuous trajectory | Smoother motion, more consistent arrival ✅ |
| Return S-curve time axis compressed 3× | Saves ~0.6 s, shape unchanged ✅ |
| Background poses changed to full-speed single-step jumps | Saves ~1 s, A4/shape detection unaffected ✅ |
| Background settle 0.38→0.25 s, median frames 5→3 | **Targets 4/5 lost their spot** ❌ |
| `SETTLE_WAIT` 0.28→0.22 s | Correction error 14.6 → 21.8 px ❌ |
| Preload segment sampled every other point | Backlash not fully cleared, error jumps ❌ |

Conclusion: **only waits that do not participate in the arrival decision may be
compressed**. Background settling, pointing settling and the preload trajectory all
belong to the accuracy path.

## 6. Final Convergence Path

```
Legacy (29–47 px corner bias)
  → static background + local map (run1: 10.44 px)
  → remove Broyden + settling criterion (run3: 10.33 px)
  → one-sided approach (run4/run5 failures → full trajectory)
  → identical arrival path for calibration and pointing (final: 26.32 px anomaly → final2: 8.62 px)
  → red-halo constraint + 40 px jump guard (verify: 8.19 px)
  → stop on no-gain correction (nogain: 8.56 px, 0.38 corrections)
  → pass-at-first-sight (onepass: 9.18 px, 0 corrections, 23.41 s)
  → main-thread Tk live trajectory window (live4: 9.66 px, 0 corrections, 25.4 s)
```

All original data is preserved in `examples/acceptance_*.json` so the statistics can be reproduced.
