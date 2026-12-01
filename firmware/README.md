# STM32F103C8T6 Firmware

[中文版](README_zh.md)

Sources copied from the project firmware directory; logic is unchanged. The
existing firmware already satisfies the "press RESET to start recognition"
requirement.

| File | Responsibility |
|---|---|
| `main_uart_gimbal.c` | Main loop: emits `READY` after init, polls UART, parses `Y.. P..`, replies `OK`/`ERR`, calls `gimbal_set()`, PC13 heartbeat |
| `uart.c/.h` | USART1, 115200 8N1, byte-wise polling with overrun-error clearing |
| `gimbal.c/.h` | Symmetric angle coordinate system, ±50° clamp, Y→PA0 / P→PA1 |
| `servo.c/.h` | TIM2 dual-channel PWM, 50 Hz, 1 µs resolution (PSC=71 / ARR=19999) |
| `delay.c/.h` | SysTick millisecond delay |

## Reset Handshake (the key to one-click demos)

```c
/* main_uart_gimbal.c, main() */
uart1_init(115200);
uart1_send_str("READY Y0.0 P0.0\r\n");   /* sent on every power-up / RESET */
```

The host-side `src/auto_start.py` listens on COM7, runs one `runner.py` round on
READY, then keeps listening. One RESET = one round, repeatable indefinitely.

STM32 only converts serial commands to PWM — recognition runs on the PC. Vision code
cannot be flashed into the microcontroller.

## Build and Flash

See [`../docs/04-flash-and-run.md`](../docs/04-flash-and-run.md) for the full guide.
Key points: STM32F103C8T6, add all `.c` files here, BOOT0=0, ST-LINK SWD
(SWDIO→PA13, SWCLK→PA14), compile to `.hex`, download with STM32CubeProgrammer.

No compiler or flashing utility was available in the development environment, so
no physical reflashing was performed. The existing firmware already emits READY
and its serial replies were verified on hardware.

## Notes

- Power servos from a separate 5 V supply and **share ground with STM32**; never pull
  servo power from the board's 5 V rail.
- Angle 0° = 90° mechanical neutral. Center both servos at 1.5 ms before attaching
  the horns.
- Keep the laser on during calibration and pointing.
