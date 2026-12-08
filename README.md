# VLABS: Vision-guided Laser Aiming with Backlash Suppression

> A low-cost closed-loop laser pointing system built around a top-down camera and an STM32F103: A4 auto-detection, 8-shape recognition, locally-weighted calibration, backlash-aware motion control, and reset-triggered repeatable demos. [中文版](README_zh.md)

![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![OpenCV](https://img.shields.io/badge/OpenCV-4.8%2B-orange)
![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-red)
![License](https://img.shields.io/badge/license-MIT-green)

A top-down camera recognizes eight printed shapes on a sheet of paper and drives a
two-axis gimbal to point a laser at each shape center in turn. **There are no hardcoded
target coordinates anywhere in the system** — swap in a randomly arranged target sheet
or move the paper and the system recalibrates automatically.

Press the STM32 reset button once to run a full round; press it again to run another.

![Showcase](assets/showcase.png)

## Results at a Glance

| Metric | Result |
|---|---|
| Shape recognition | 8/8, no misses or false positives |
| Pointing accuracy (≤20 px ≈ 7.4 mm) | **8/8** |
| Center lock (≤10 px ≈ 3.7 mm) | 6/8 |
| Mean error | **9.18 px (3.42 mm)** |
| Max error | 13.99 px |
| Closed-loop corrections | **0** (all eight targets solved on the first attempt) |
| Time per target | 2.13 s |
| Full run (including 8 × 0.5 s dwell) | **23.41 s** |

![Error distribution](assets/charts/error_chart.png)

Per-target data: [`docs/05-results.md`](docs/05-results.md).
Raw acceptance record: [`examples/acceptance_final.json`](examples/acceptance_final.json).

## Key Features

- **Static background modeling instead of color thresholds.** Three poses are captured
  with the laser at different positions and combined with a per-pixel minimum, yielding
  a laser-free background. In the difference image the laser is the only bright source —
  pink shapes, red reflections and white desk surfaces all cancel out naturally. No
  `EXTRA_EXCLUDE` coordinate hacks required.
- **Overexposed-white-core plus red-halo criterion.** A genuine laser core must be
  saturated across all three channels *and* surrounded by red scattering light. Desk
  reflections are rejected (they once caused a 251 px first-shot error).
- **Locally weighted quadratic bidirectional mapping.** k=14 Gaussian-weighted
  regression with IRLS; pixel→angle is solved in one step. No Newton iteration, no
  initial-guess sensitivity, and no `clamp_to_box()` clipping — the root cause of the
  old 29–47 px corner bias.
- **Designed around real servo physics.** Measured static friction ≈1° (21 px) and
  backlash ≈22 px. Every approach first preloads 2° from a fixed direction, then
  returns along an S-curve; calibration and pointing use the exact same arrival path.
- **Pass-at-first-sight, zero redundant motion.** A first solution within 20 px is
  accepted immediately — no sub-deadband corrections are issued (they made accuracy
  worse and looked like "lock, then drift"). The 10 px figure is kept only as a
  center-lock statistic.
- **Live trajectory window.** Built with tkinter + Pillow because this machine's OpenCV
  has no highgui backend. Shows the video feed, A4 outline, shape indices, route taken,
  and the laser trail.
- **Reset-triggered demos.** STM32 emits `READY` on reset; a PC daemon receives it,
  runs one round, then goes back to listening. One press = one round, indefinitely.

## System Architecture

```mermaid
flowchart LR
    CAM[Top-down camera] -->|video| PC[PC / OpenCV<br/>recognition · calibration · closed loop]
    PC -->|Y pitch P yaw| MCU[STM32F103C8T6<br/>UART parser]
    MCU -->|2 × 50 Hz PWM| SERVO[Two-axis gimbal]
    SERVO --> LASER[Laser module]
    LASER -.spot feedback.-> CAM
    BTN[Reset button] -->|READY| MCU
    MCU -->|READY handshake| PC
    PC -->|live view| WIN[tkinter window]
```

## Repository Layout

```
VLABS/
├── README.md                    This file
├── README_zh.md                 Chinese version
├── LICENSE                      MIT
├── requirements.txt             Python dependencies
├── run_demo.bat                 Windows one-click launcher
├── docs/
│   ├── 01-hardware.md           BOM, wiring, assembly, serial protocol
│   ├── 02-algorithm.md          Vision, calibration, motion, closed loop
│   ├── 03-debugging.md          Debugging log: failures, root causes, fixes
│   ├── 04-flash-and-run.md      Firmware build/download, reset trigger
│   ├── 05-results.md            Final metrics, per-target data, comparisons
│   └── zh/                      Chinese versions of all five documents
├── src/                         Host-side Python modules
│   ├── config.py                Tunable parameters
│   ├── capture.py               Camera + acquisition thread
│   ├── vision.py                Background model, laser core, A4, shapes
│   ├── motion.py                Serial, S-curve, one-sided approach
│   ├── mapping.py               Locally weighted quadratic bidirectional map
│   ├── runner.py                Main pipeline
│   ├── live_view.py             Live trajectory window
│   ├── auto_start.py            Reset-trigger daemon
│   ├── io_u.py                  Unicode-safe image/JSON IO
│   └── tools/                   Self-checks and offline diagnostics
├── firmware/                    STM32 sources (register-level, no HAL)
├── assets/                      Screenshots, diagrams, charts, demo GIF
└── examples/                    Calibration model and acceptance JSON samples
```

## Quick Start

### Hardware

| Part | Notes |
|---|---|
| Camera | USB UVC, 1280×720, ~400 mm above the table, A4 fully in frame |
| MCU | STM32F103C8T6 minimum system board |
| Serial | USB-TTL (FT232 / CH340), 115200 8N1 |
| Gimbal | Two-axis metal bracket + two 9 g analog servos |
| Laser | Red laser module, continuously on |
| Target | Dark A4 landscape with 8 colored shapes |
| Power | Separate 5 V supply for servos, common ground with STM32 |

See [`docs/01-hardware.md`](docs/01-hardware.md) for the full BOM and wiring table.

### Software

```bash
pip install -r requirements.txt

# Single round with the live trajectory window
python src/runner.py --window

# Reset-triggered mode: one RESET = one round, repeatable
python src/auto_start.py --window
```

On Windows, `run_demo.bat` is equivalent to `python src/auto_start.py --window`.
If your serial port is not the default, edit `PORT` in `src/config.py` or pass
`--port COMx`.

### Calibration

On first run, or after replacing the target sheet:

```bash
python src/runner.py --recalib
```

A 7×7 grid takes about 62 seconds. The model stores the A4 corners as a scene
fingerprint; moving the paper by more than 25 px invalidates it automatically.

## Documentation

| Document | Contents |
|---|---|
| [Hardware](docs/01-hardware.md) | BOM, wiring, assembly, serial protocol |
| [Algorithm](docs/02-algorithm.md) | Vision, calibration, control, closed loop |
| [Debugging log](docs/03-debugging.md) | From legacy defects to final convergence, with failed runs |
| [Flash & run](docs/04-flash-and-run.md) | Firmware build/download, reset trigger, autostart, troubleshooting |
| [Results](docs/05-results.md) | Final metrics, per-target results, multi-round comparison |

Chinese versions: [README_zh.md](README_zh.md) · [docs/zh/](docs/zh/)

## About the Debugging Log

This system was not written in one shot. The inherited implementation had seven
structural defects (color-threshold exclusion hardcodes, global quadratic fit with box
clipping, trajectory planned from a fixed home, fixed sleeps for settling), producing a
29–47 px corner bias. It was rewritten from scratch and validated over a dozen real
rounds, including some spectacular failures (0/8 success, 854 px max error, laser
locked onto a 251 px white-desk reflection). Every symptom, root cause and fix is
documented in [`docs/03-debugging.md`](docs/03-debugging.md).

![Demo](assets/demo.gif)

## License

[MIT](LICENSE) — free for coursework, personal projects and derivative work.
Please keep the attribution notice when redistributing.
