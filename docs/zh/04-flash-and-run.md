# 04 · 烧录与运行

## 先说结论

**如果板子里已有本项目固件，不需要重新烧录。**
`firmware/main_uart_gimbal.c` 在 `main()` 里第一件事就是：

```c
uart1_init(115200);
uart1_send_str("READY Y0.0 P0.0\r\n");
```

每次上电 / 按 RESET 都会发一行 `READY`，这是"复位即开始识别"的握手信号。
本项目已实测串口链路正常（下发 `Y-26.00 P15.00` 回 `OK Y-26.0 P15.0`）。

> STM32 只负责「串口指令 → 两路 PWM」，摄像头接在 PC 上，识别在 PC 端 Python 里跑。
> 视觉算法不可能烧进单片机。烧录的是这份不到 10KB 的固件。

## 一键演示（不烧录）

1. 连好硬件（见 [`01-hardware.md`](01-hardware.md)）；
2. 安装依赖并启动守护：

```bash
pip install -r requirements.txt
python src/auto_start.py --window
```

3. 屏幕出现 `监听 COM7 … 请按 STM32 板上的 RESET 键开始一轮…` 并弹出实时窗口；
4. **按一次 RESET** → 自动跑一轮；结束后**再按 RESET** 可无限重复。

`auto_start.py` 收到 READY 后会先关闭串口（相机与 COM7 独占），
把串口让给 `runner.py`；一轮结束后重新打开并清掉堆积的 `OK` 回显。

自测（不按复位键）：

```bash
python src/auto_start.py --test        # 直接跑一轮
python src/runner.py --window          # 单轮 + 实时窗口
python src/runner.py --recalib         # 首次 / 换纸：重新标定
```

串口不是默认值时，改 `src/config.py` 的 `PORT`，或用
`python src/auto_start.py --port COMx --window`。

## 重新烧录固件

### 什么时候需要

- 空板 / 换了 STM32；
- 复位后串口收不到 `READY`；
- 要改 PWM 引脚、波特率、角度限幅等底层参数。

### 准备

- ST-LINK V2（或板载 ST-LINK），驱动正常；
- Keil MDK-ARM + `Keil.STM32F1xx_DFP`，或 STM32CubeIDE；
- STM32CubeProgrammer（或 Keil 下载器）；
- `firmware/` 下 9 个源码文件。

### 编译

新建 STM32F103C8T6 工程（Flash 128KB、72MHz），加入 `firmware/` 下全部 `.c`，
包含路径指向该目录。源码是寄存器风格，不依赖 HAL；Keil 勾选生成 `.hex`。

### ST-LINK 接线

| ST-LINK | STM32F103C8T6 |
|---|---|
| SWDIO | PA13 |
| SWCLK | PA14 |
| GND | GND |
| 3.3V | 3.3V（或板子独立供电） |

`BOOT0 = 0`。SWD 只需 4 根线，不必接 NRST。

### 下载与校验

1. STM32CubeProgrammer → 选 ST-LINK → `Connect`，应读到 Device ID `0x410`、Flash 128KB；
2. 载入 `.hex` → `Download` → 校验通过；
3. `Disconnect`，按一次 RESET；
4. 串口助手（115200 8N1）应收到 `READY Y0.0 P0.0`；
   发 `Y0.0 P0.0\n` 应回 `OK Y0.0 P0.0`。

两项都通过即可回到"一键演示"步骤。

## 串口协议

| 项 | 值 |
|---|---|
| 指令 | `Y<俯仰角> P<偏航角>\n`，单位度，浮点 |
| 回复 | `OK Y.. P..` / `ERR` |
| 复位握手 | `READY Y0.0 P0.0\r\n` |
| 限幅 | ±50°，脉宽 944~2056µs，周期 20ms |
| 轴交换 | PA0=俯仰、PA1=偏航；上位机已做软件交换 |

## 故障排查

| 现象 | 检查 |
|---|---|
| 按 RESET 没反应 | 串口助手能否收到 `READY`；COM 口号；FT232 TX/RX 是否交叉 |
| 串口打不开 | 关掉串口助手；守护与 runner 不能同时占 COM7 |
| 画面全黑 | 不要设 `CAP_PROP_AUTO_EXPOSURE=0.25`（会跨进程残留）；代码已设回 0.75 |
| 识别不到 8 个图形 | 光照稳定、A4 完整入画、激光常亮；必要时 `--recalib` |
| 云台抖动 | 舵机独立 5V 供电并与 STM32 共地 |
| 窗口没弹出 | 看控制台是否提示创建失败；关窗不影响定位流程 |
| 换纸后误差变大 | 四角指纹偏移 >25px 会自动作废模型，执行 `--recalib` |
