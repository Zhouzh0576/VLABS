# VLABS：基于机器视觉的激光指向与回差抑制系统

> A vision-guided laser pointing system: A4 auto-detection, 8-shape recognition, locally-weighted calibration, backlash-aware control, and reset-triggered repeatable demos.

![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![OpenCV](https://img.shields.io/badge/OpenCV-4.8%2B-orange)
![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-red)
![License](https://img.shields.io/badge/license-MIT-green)

俯视摄像头识别桌面上的 8 个图形，驱动二自由度云台把激光逐个指向图形中心。
整套系统**不含任何硬编码目标坐标**：换一张随机靶纸、移动纸面后仍能自动重新标定。
按一次 STM32 复位键跑一轮，再按再跑，可反复演示。

![效果展示](assets/showcase.png)

## 效果速览

| 指标 | 结果 |
|---|---|
| 图形识别 | 8/8，无漏检无误检 |
| 指向达标（≤20px ≈ 7.4mm） | **8/8** |
| 锁定中心（≤10px ≈ 3.7mm） | 6/8 |
| 平均误差 | **9.18 px（3.42 mm）** |
| 最大误差 | 13.99 px |
| 闭环修正次数 | **0**（8 个目标全部一次到位） |
| 单目标耗时 | 2.13 s |
| 全流程（含 8×0.5s 停留） | **23.41 s** |

![误差分布](assets/charts/error_chart.png)

详细逐目标数据见 [`docs/05-results.md`](docs/05-results.md)，
原始验收记录见 [`examples/acceptance_final.json`](examples/acceptance_final.json)。

## 核心特性

- **静态背景建模代替颜色阈值**：3 个姿态逐像素取最小值得到无激光底图，激光在差分图里是唯一亮源。粉红方块、红色反光、白桌面全部天然归零——不需要 `EXTRA_EXCLUDE` 之类的硬编码排除表。
- **过曝白核 + 红晕双重判据**：真激光白核必须三通道近饱和，且邻域存在红色散射光晕；白桌面反光被排除（曾造成 251px 首测错误）。
- **局部加权二次双向映射**：k=14 近邻高斯加权回归 + IRLS，像素→角度一步解出，没有牛顿迭代、初值敏感和 `clamp_to_box` 裁剪（旧方案边角 29~47px 固定偏差的根因）。
- **面向真实舵机特性设计**：实测静摩擦死区约 1°（21px）、回程空程约 22px。每次定位固定方向预压 2° 越过空程，再用 S 曲线压回；标定与瞄准使用完全相同的到达方式。
- **达标即停，零多余动作**：首解 ≤20px 直接锁定，不再下发小于死区的小修正（实测这类修正会让误差变大，观感上就是"锁定后跑偏"）。10px 只用于统计真正压进中心的个数。
- **实时轨迹窗口**：tkinter + Pillow（本机 OpenCV 未编译 highgui），显示画面、A4 边框、图形编号、定位路线与激光轨迹。
- **复位触发**：STM32 复位发 `READY`，PC 守护程序收到即跑一轮，结束后继续监听；按一次跑一轮，可无限重复。

## 系统架构

```mermaid
flowchart LR
    CAM[俯视摄像头] -->|视频流| PC[PC / OpenCV<br/>识别 · 标定 · 闭环解算]
    PC -->|Y俯仰 P偏航| MCU[STM32F103C8T6<br/>串口解析]
    MCU -->|2路50Hz PWM| SERVO[双轴舵机云台]
    SERVO --> LASER[激光笔]
    LASER -.光斑反馈.-> CAM
    BTN[复位键] -->|READY| MCU
    MCU -->|READY 握手| PC
    PC -->|实时画面/轨迹| WIN[tkinter 窗口]
```

## 目录结构

```
VLABS/
├── README.md                    本文件
├── LICENSE                      MIT
├── requirements.txt             Python 依赖
├── run_demo.bat                  Windows 一键启动（复位触发 + 实时窗口）
├── docs/
│   ├── 01-hardware.md           硬件清单、接线、机械装配、串口协议
│   ├── 02-algorithm.md          视觉/标定/运动/闭环算法原理
│   ├── 03-debugging.md          调试实录：旧方案缺陷、7轮迭代、环境坑
│   ├── 04-flash-and-run.md      固件编译烧录、复位触发、开机自启
│   └── 05-results.md            最终验收数据、逐目标结果、多轮对照
├── src/                         上位机核心代码
│   ├── config.py                全部可调参数
│   ├── capture.py               相机 + 采集线程
│   ├── vision.py                背景建模、白核、A4、图形识别
│   ├── motion.py                串口、S 曲线、单向逼近
│   ├── mapping.py               局部加权二次双向映射
│   ├── runner.py                主流程
│   ├── live_view.py             实时轨迹窗口
│   ├── auto_start.py            复位触发守护
│   ├── io_u.py                  中文路径安全 IO
│   └── tools/                   自检与离线诊断脚本
├── firmware/                    STM32 源码（寄存器风格，无 HAL）
├── assets/                      截图、示意图、图表、演示 GIF
└── examples/                    标定模型与验收数据样本
```

## 快速开始

### 硬件

| 部件 | 说明 |
|---|---|
| 摄像头 | USB UVC，1280×720，俯视约 400mm，A4 完整入画 |
| 主控 | STM32F103C8T6 最小系统板 |
| 串口 | USB-TTL（FT232 / CH340），115200 8N1 |
| 云台 | 二自由度金属支架 + 2 个 9g 模拟舵机 |
| 激光 | 红色激光笔，常亮 |
| 靶纸 | 深色 A4 横向，8 个彩色图形 |

详见 [`docs/01-hardware.md`](docs/01-hardware.md)（BOM、接线表、装配注意）。

### 软件

```bash
pip install -r requirements.txt

# 单轮流程 + 实时轨迹窗口
python src/runner.py --window

# 复位触发模式：按一次 RESET 跑一轮，可反复
python src/auto_start.py --window
```

Windows 下可直接双击 `run_demo.bat`，等价于 `python src/auto_start.py --window`。
串口号不是默认值时，进 `src/config.py` 改 `PORT`，或用 `--port COMx`。

### 标定

首次运行或换纸后执行：

```bash
python src/runner.py --recalib
```

7×7 网格采样约 62 秒；标定模型保存 A4 四角作为场景指纹，纸面移动 >25px 自动作废。

## 文档索引

| 文档 | 内容 |
|---|---|
| [硬件](docs/01-hardware.md) | BOM、接线、机械装配、串口协议 |
| [算法](docs/02-algorithm.md) | 视觉、标定、控制、闭环的完整原理 |
| [调试实录](docs/03-debugging.md) | 从旧方案缺陷到最终收敛，含失败轮次数据与踩坑 |
| [烧录与运行](docs/04-flash-and-run.md) | 固件编译下载、复位触发、开机自启、故障排查 |
| [结果](docs/05-results.md) | 最终指标、逐目标数据、多轮对照 |

## 关于调试过程

这套系统不是一次写成的。交接版本存在 7 处结构性缺陷（颜色阈值硬编码排除、
全局二次曲面 + box 裁剪、从固定 home 规划轨迹、固定 sleep 等停稳等），
实测边角目标固定偏差 29~47px。本项目从头重写，并在实机上跑了十几轮验收，
其中包含几次明显翻车（0/8、最大误差 854px、光斑跳到白桌面 251px）。
每一轮的现象、根因与修复都记录在 [`docs/03-debugging.md`](docs/03-debugging.md)。

![演示](assets/demo.gif)

## License

[MIT](LICENSE) — 可自由用于课程作业、个人项目与二次开发。引用时请保留原作者信息。
