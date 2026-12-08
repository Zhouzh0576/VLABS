# STM32F103C8T6 固件源码

从原项目 `firmware/` 整理而来，未改动逻辑（现有固件已满足「复位即开始识别」需求）。

| 文件 | 职责 |
|---|---|
| `main_uart_gimbal.c` | 主程序：初始化后发 `READY Y0.0 P0.0`，主循环持续轮询串口、解析 `Y.. P..`、回 `OK`/`ERR`、调用 `gimbal_set()`；PC13 心跳灯 |
| `uart.c/.h` | USART1，115200 8N1，逐字节轮询 + 清 ORE（避免 1ms 定时读导致丢字节） |
| `gimbal.c/.h` | 对称角度坐标系、±50° 限幅、Y→PA0 / P→PA1 |
| `servo.c/.h` | TIM2 双通道 PWM，50Hz，1µs 分辨率（PSC=71 / ARR=19999） |
| `delay.c/.h` | SysTick 毫秒延时 |

## 复位握手（一键演示的关键）

```c
/* main_uart_gimbal.c, main() */
uart1_init(115200);
uart1_send_str("READY Y0.0 P0.0\r\n");   /* 每次上电 / 按 RESET 都会发这一行 */
```

PC 端 `laser_aim/auto_start.py` 常驻监听 COM7，收到 `READY` 就跑一轮
`runner.py`；一轮结束后继续监听，再按 RESET 可再次触发。

## 编译 / 烧录

详见工作区根目录《烧录与一键运行说明.md》。
要点：STM32F103C8T6、加入本目录全部 `.c`、BOOT0=0、ST-LINK SWD
（SWDIO→PA13、SWCLK→PA14）、编译出 hex 后用 STM32CubeProgrammer 下载。
当前环境未安装编译器与烧录软件，因此未执行物理烧录。

## 注意

- 舵机必须独立 5V 供电，且与 STM32 **共地**，不得从板载 5V 取电；
- 角度 0° = 舵机 90° 机械中位；装配支架前先让两路 PWM 都输出 1.5ms；
- 激光笔调试期间保持常亮。
