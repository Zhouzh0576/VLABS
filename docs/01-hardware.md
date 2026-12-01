# 01 · Hardware

## System Overview

```mermaid
flowchart TB
    subgraph PC["PC side"]
        CAM[Top-down USB camera]
        APP[Host Python<br/>recognition · calibration · closed loop]
        WIN[Live trajectory window]
        CAM --> APP --> WIN
    end

    subgraph MCU["Controller"]
        FT[USB-TTL<br/>FT232 / CH340]
        STM[STM32F103C8T6]
        FT <--> STM
    end

    subgraph MECH["Actuator"]
        YAW[Yaw servo PA1]
        PIT[Pitch servo PA0]
        LAS[Laser module]
        YAW --> LAS
        PIT --> YAW
    end

    APP -->|Y.. P.. commands| FT
    STM -->|50 Hz dual PWM| MECH
    LAS -.spot feedback.-> CAM
    RST[Reset button] --> STM
    STM -->|READY handshake| APP
```

## Bill of Materials

| Part | Specification | Qty | Notes |
|---|---|---|---|
| Camera | USB UVC, 1280×720, MJPG | 1 | ~400 mm top-down, A4 fully in frame; auto exposure required |
| MCU | STM32F103C8T6 minimum board | 1 | 72 MHz, TIM2 dual-channel PWM |
| USB-TTL | FT232 or CH340, 115200 8N1 | 1 | Check COM port in Device Manager |
| Servos | 9 g analog (MG90S-class) | 2 | **Separate 5 V supply** |
| Gimbal | Two-axis metal bracket | 1 | With servo horns and long screws |
| Laser | Red laser module, 5 V | 1 | Continuously on during operation |
| Target | Dark A4 landscape 297×210 mm | 1 | Circle, triangle, square, star × 8 shapes |
| Power | 5 V / 2 A servo supply | 1 | Must share ground with STM32 |
| Wiring | Jumper wires | — | ST-LINK needed for firmware download |

Typical cost: roughly 150–250 CNY, depending on what you already own.

## Wiring

### USB-TTL ↔ STM32

| USB-TTL | STM32F103C8T6 |
|---|---|
| TX | PA10 (USART1_RX) |
| RX | PA9 (USART1_TX) |
| GND | GND |

### STM32 ↔ Servos / Pin Map

| Signal | Pin | Notes |
|---|---|---|
| Pitch PWM | PA0 (TIM2_CH1) | Internally mapped to the `Y` field of commands |
| Yaw PWM | PA1 (TIM2_CH2) | Internally mapped to the `P` field of commands |
| UART | PA9 / PA10 | USART1, 115200 8N1 |
| Heartbeat | PC13 | Blinks at ~1 Hz |

> **Axis-swap gotcha**: PA0 physically drives pitch and PA1 drives yaw, while the
> serial command is `Y<pitch> P<yaw>` and the firmware variable names mean the
> opposite. The host applies a software swap in `motion.Gimbal._write()` —
> do not swap it twice.

### PWM Parameters

| Item | Value |
|---|---|
| Period | 20 ms (50 Hz) |
| Angle limit | ±50° |
| Pulse width | 944–2056 µs (1 µs resolution) |
| Neutral | 1500 µs = 90° mechanical, corresponding to software angle 0° |

## Mechanical Assembly

1. **Center before mounting horns.** Power up with both PWM channels at 1.5 ms
   (software angle 0°), then attach the horns and bracket. This prevents the servos
   from slamming into their mechanical stops at power-on.
2. **Keep the two axes orthogonal.** Non-orthogonal pitch/yaw axes add coupling that
   the calibration model can only partly absorb, and increase backlash.
3. **Fix the laser firmly.** A loose laser drifts relative to the gimbal; no amount of
   closed-loop correction will stabilize it.
4. **Do not skimp on power.** Servos draw significant peak current — use a separate
   5 V supply with a common ground to STM32. Powering them from the board's 5 V rail
   causes jitter and serial corruption.
5. **Fix the paper and camera.** The calibration model stores A4 corners as a scene
   fingerprint; moving the paper more than 25 px invalidates it. Recalibrate after
   bumping the camera.

## Serial Protocol

| Item | Value |
|---|---|
| Baud rate | 115200, 8N1 |
| Command | `Y<pitch> P<yaw>\n`, degrees, floating point |
| Success reply | `OK Y.. P..` |
| Error reply | `ERR` |
| Reset handshake | `READY Y0.0 P0.0\r\n` (one line on each power-up / RESET) |

Example:

```
>>> Y-26.00 P15.00
<<< OK Y-26.0 P15.0
```

## Measured Mechanical Characteristics (Important)

Step the servo by 0.2° forward then backward and record the spot:

| Phase | Angle change | Spot displacement |
|---|---|---|
| Forward 1 | 18.0° → 18.8° (4 × 0.2°) | ≤0.5 px |
| Forward 2 | 18.8° → 19.0° | 21.4 px |
| Reverse | 19.0° → 18.0° (5 × 0.2°) | ≤0.6 px |
| Same angle, forward vs reverse | 18.2–18.8° | 21–22 px apart |

**Conclusion**: effective static-friction deadband ≈1° (≈21 px), backlash ≈22 px.
This explains why the system "can reach the shape area but cannot lock the center",
and is the physical premise behind every control decision.
Reproduce with [`src/tools/deadband_test.py`](../src/tools/deadband_test.py).
