# 04 · Flashing and Running

## Bottom Line

**If the board already carries this project's firmware, no reflashing is needed.**
`firmware/main_uart_gimbal.c` starts `main()` with:

```c
uart1_init(115200);
uart1_send_str("READY Y0.0 P0.0\r\n");
```

One `READY` line is emitted at each power-up / RESET; it is the handshake behind
"press reset to start recognition". The serial link was verified on real hardware
(`Y-26.00 P15.00` → `OK Y-26.0 P15.0`).

> STM32 only converts serial commands to two PWM outputs. The camera is connected to
> the PC and recognition runs in Python there — vision code cannot be flashed into
> the microcontroller. What you flash is this <10 KB firmware.

## One-Click Demo (no flashing)

1. Wire the hardware (see [`01-hardware.md`](01-hardware.md)).
2. Install dependencies and start the daemon:

```bash
pip install -r requirements.txt
python src/auto_start.py --window
```

3. The console shows `Listening on COM7 … press STM32 RESET to start a round` and the
   live trajectory window opens.
4. **Press RESET once** → one full round runs. **Press again** to run another.

On receiving READY, `auto_start.py` closes the serial port (camera and COM port are
exclusive) so `runner.py` can take over; after the round it reopens the port and
clears buffered `OK` replies.

Self-test without a reset:

```bash
python src/auto_start.py --test        # run one round immediately
python src/runner.py --window          # single round with live window
python src/runner.py --recalib         # first run / new sheet: recalibrate
```

If your port is not the default, edit `PORT` in `src/config.py` or pass
`python src/auto_start.py --port COMx --window`.

## Reflashing the Firmware

### When needed

- Blank board / replacement STM32;
- no `READY` is received after reset;
- you need to change PWM pins, baud rate or angle limits in the low-level code.

### Preparation

- ST-LINK V2 (or on-board ST-LINK) with working drivers;
- Keil MDK-ARM + `Keil.STM32F1xx_DFP`, or STM32CubeIDE;
- STM32CubeProgrammer (or Keil's downloader);
- the nine source files in `firmware/`.

### Build

Create an STM32F103C8T6 project (128 KB Flash, 72 MHz), add all `.c` files from
`firmware/` and set the include path to that directory. Sources are register-level
and do not depend on HAL. In Keil, enable "Create HEX File".

### ST-LINK Wiring

| ST-LINK | STM32F103C8T6 |
|---|---|
| SWDIO | PA13 |
| SWCLK | PA14 |
| GND | GND |
| 3.3V | 3.3V (or power the board separately) |

Keep `BOOT0 = 0`. SWD needs only four wires; NRST is optional.

### Download and Verify

1. STM32CubeProgrammer → select ST-LINK → `Connect`; expect Device ID `0x410`, 128 KB Flash;
2. load the `.hex` → `Download` → verification passes;
3. `Disconnect`, press RESET;
4. a serial terminal (115200 8N1) should show `READY Y0.0 P0.0`;
   sending `Y0.0 P0.0\n` should return `OK Y0.0 P0.0`.

Once both checks pass, return to the one-click demo section.

## Serial Protocol

| Item | Value |
|---|---|
| Command | `Y<pitch> P<yaw>\n`, degrees, float |
| Reply | `OK Y.. P..` / `ERR` |
| Reset handshake | `READY Y0.0 P0.0\r\n` |
| Limits | ±50°, 944–2056 µs, 20 ms period |
| Axis swap | PA0=pitch, PA1=yaw; host already applies the software swap |

## Troubleshooting

| Symptom | Check |
|---|---|
| No response to RESET | Does a serial terminal see `READY`? Correct COM port? FT232 TX/RX crossed? |
| Port won't open | Close the serial terminal; daemon and runner cannot share COM7 |
| Black video | Never set `CAP_PROP_AUTO_EXPOSURE=0.25` (it persists across processes); code sets 0.75 |
| Fewer than 8 shapes detected | Stable lighting, A4 fully in frame, laser on; run `--recalib` if needed |
| Gimbal jitter | Separate 5 V servo supply with common ground |
| Window does not open | Look for a creation-failure message; closing the window does not stop pointing |
| Large error after replacing the sheet | Corner fingerprint drift >25 px invalidates the model — run `--recalib` |
