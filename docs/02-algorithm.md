# 02 · Algorithm

The full chain: **static background modeling → spot/shape localization → locally
weighted bidirectional mapping → S-curve one-sided approach → pass-at-first-sight**.

## 1. Static Background Modeling (replacing color thresholds)

Capture one frame at each of K=3 laser poses:

```
bg(x,y) = minₖ fₖ(x,y)
fg(x,y) = max(0, f(x,y) − bg(x,y))
```

The laser occupies any pixel in at most one frame, so the `min` erases it completely;
printed shapes are present in every frame and survive intact.

Consequences:

- `fg` contains only the laser → static pink shapes, white desk surfaces and cables
  naturally evaluate to zero;
- `bg` is a clean laser-free target sheet → no missed shapes even when the laser
  covers one;
- no hardcoded exclusion coordinates, three-position voting, occlusion exceptions,
  prediction-gate state machine or similar patches.

## 2. Overexposed White Core and Red Halo

A candidate core must satisfy all three:

1. Per-channel foreground increment `fg.min(axis=2) > 55`;
2. Absolute saturation `min(B,G,R) ≥ 220` in the original frame;
3. A red scattering halo nearby: `R − max(G,B) > 22`, dilated by a 21×21 kernel
   and covering the candidate center.

Rule 2 prevents the "increment-only" criterion from merging illuminated colored shapes
into the core (measured center bias 10–20 px). Rule 3 rejects white desk reflections,
which once caused a 251 px first-shot error that a re-approach could not shake off.

The final center is the minimum enclosing circle center; static jitter σ≈0.3 px.

Additional constraints:

- the spot must lie inside the A4 quadrilateral (`pointPolygonTest` < −15 px is invalid);
- during correction, a single displacement >40 px is treated as a false detection and
  the previous trusted position is reused;
- with a predicted position, the gate is 260 px; if no candidate is nearby, return
  "lost" rather than falling back to the whole pool.

## 3. A4 Detection and Shape Centers

- Otsu threshold on grayscale → morphological close/open → largest convex hull;
- `approxPolyDP` at several epsilon values, validating area, convexity, edge ratio
  (1.25–1.58) and interior angles;
- shape recognition runs on `bg` using HSV saturation, area 140–2600 px, at least 26 px
  from the paper edge;
- center = **minimum enclosing circle center**, more centered than ellipse fitting
  for concave shapes such as triangles and stars.

Measured paper: 795×570 px, ratio 1.397 (A4=1.414), 1 px≈0.374 mm, corner error <20 px.

## 4. Locally Weighted Quadratic Bidirectional Mapping

The global quadratic surface (legacy residual 25.6/20.9 px) was replaced by a
query-point neighborhood regression:

- k=14 nearest samples, Gaussian bandwidth adaptive to 2.2× the sample spacing;
- IRLS / Huber iterations suppress outliers;
- feature vector `[α², ρ², αρ, α, ρ, 1]`, α = yaw, ρ = pitch.

**Forward** `angles → pixels`: quadratic terms give an analytic Jacobian
`J = ∂(x,y)/∂(α,ρ)`.

**Inverse** `pixels → angles`: a second locally weighted regression in pixel space
solves the angles in one step. No Newton iteration, no initial-guess sensitivity,
no divergence, and no `clamp_to_box()` clipping — the root cause of the legacy
29–47 px corner bias. Extrapolation beyond the sampled convex hull is gentle and
reports the extrapolation distance.

Offline comparison (synthetic data with perspective/distortion/servo nonlinearity):

| Model | In-sample RMS | Out-of-range open-loop RMS |
|---|---|---|
| Global quadratic + clamp (legacy) | 2.56 px | **52.70 px** |
| Locally weighted linear | 4.54 px | — |
| Locally weighted quadratic (this work) | **2.25 px** | **11.99 px** |

Real 7×7=49 point calibration (48 valid) gives leave-one-out RMS 9.49 px / median
5.33 px. Note that leave-one-out excludes the query point itself and therefore
overestimates operational error; measured inverse→forward round-trip RMS is ≈6.4 px.

## 5. S-Curve Motion (quintic smoothstep)

```
s(u) = 10u³ − 15u⁴ + 6u⁵
peak velocity     v_max = 1.875·d/T
peak acceleration a_max = 5.7735·d/T²
```

Total duration is solved as `T = max(t_v, t_a, 0.08)` from `30°/s` and `180°/s²`.
Velocity and acceleration are both zero at the endpoints, strictly bounded, with no
post-hoc normalization. `move_to()` always starts from the **actual last commanded
angle**, not an assumed home.

### One-Sided Approach

Preload and return are merged into two trajectory segments on a **single time axis**:

```
current angle → (target − 2°) → target
```

- A fixed 2° preload crosses the 1° backlash; calibration and pointing use the same
  arrival path;
- quintic smoothstep has zero velocity and acceleration at segment boundaries, so the
  splice has no velocity discontinuity;
- the preload must complete its trajectory: a single-step jump plus fixed sleep fails
  over 20° spans, where the next segment begins before the servo arrives and the same
  commanded angle yields spots 200 px apart.

This single change reduced calibration leave-one-out residual from 23.5 px to 9.3 px,
and first-solution error from 20–30 px to 5–15 px.

## 6. Closed Loop: Pass at First Sight

- **Settling criterion**: accept a reading only when two consecutive frames differ by
  less than 1.8 px;
- **Correction**: local-model Jacobian + damped least squares, step capped at 0.8° for
  small errors to prevent overshoot;
- **Pass-at-first-sight**: a first solution within 20 px locks immediately and issues
  **no correction at all**;
- **Fallback**: above 20 px, at most two corrections with deadband awareness and
  no-gain detection;
- **Jump guard**: displacement >40 px is a false detection; reuse the last trusted
  position and never perform a "return to best observation" gimbal move;
- **Paper constraint**: candidates must lie inside A4;
- **Abnormal first shot**: if >60 px, re-approach from the work center once.

Why no closed-loop fine lock? On this 1° deadband servo, a 10–15 px error resolves to a command smaller than one mechanical step; corrections often make things worse
(`14.6 → 21.8 px`) and look like "locked, then drifted". Mean first-solution error
(8.27 px) was actually better than after correction (8.56 px).

## 7. Live Window Architecture

The local OpenCV 5.1.0 has no highgui backend (`cv2.imshow` raises
`function is not implemented`), so the window uses **tkinter + Pillow** and cv2 only
for drawing.

- `capture.py` runs a background acquisition thread that caches the newest frame and
  a frame sequence number;
- `read()` waits for a **new frame** (otherwise the settling criterion compares the
  same frame and falsely declares the servo stationary);
- the Tk window is created on the **main thread** and pumped manually (creating it in
  a worker thread raises `Tcl_AsyncDelete`);
- serial commands, settling waits and the dwell period all call `pump()` so the picture
  keeps refreshing.

Displayed: A4 outline, 8 numbered shapes, highlighted current target, visited route
with order, last 260 points of laser trail, round/target index and live error.

## 8. Reset Trigger

STM32 emits `READY Y0.0 P0.0` on reset. `auto_start.py` listens on the serial port,
closes it on READY (camera and COM port are exclusive), launches `runner.py`, then
reopens the port and clears accumulated `OK` replies. One RESET = one round,
repeatable indefinitely.
