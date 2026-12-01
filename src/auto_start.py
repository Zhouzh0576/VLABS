#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""复位触发守护程序：按 STM32 复位键 = 跑一轮识别与指向，可反复触发。

原理
----
STM32 的 main_uart_gimbal.c 在上电/复位时通过 USART1 发送
    READY Y0.0 P0.0\r\n
本程序常驻监听 COM7，一旦收到 READY 就：
    1. 关闭串口（runner.py 需要独占 COM7 与摄像头）；
    2. 启动一轮 runner.py（精锁档：识别 8 图形 → 逐个指向 → 每点停 0.5s → 回中位）；
    3. 等这一轮结束后重新打开串口，继续等待下一次 READY。
因此一轮结束后再按复位键，就会再跑一轮，可反复演示。

注意 STM32 只负责「串口指令 → 两路 PWM」，图像识别在 PC 端；
所以「复位即开始识别」是固件握手 + PC 守护程序共同完成的，
不需要（也无法）把视觉算法烧进单片机。

    python auto_start.py                 # 正常：等待复位触发
    python auto_start.py --test          # 自测：不等 READY，直接跑一轮
    python auto_start.py --once          # 只跑一轮后退出
"""
import argparse
import os
import subprocess
import sys
import time

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import config as C

try:
    import serial
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable


def open_port(port, baud, timeout=0.05):
    if serial is None:
        raise RuntimeError("未安装 pyserial")
    s = serial.Serial(port, baud, timeout=timeout)
    time.sleep(0.15)
    s.reset_input_buffer()
    return s


def wait_ready(port, baud, stop=None, poll=0.02):
    """阻塞等待固件复位时发出的 READY；返回串口对象（仍打开）。"""
    print(f"\n[等待] 监听 {port} @ {baud}，请按 STM32 板上的 RESET 键开始一轮…", flush=True)
    while True:
        if stop is not None and stop():
            return None
        try:
            s = open_port(port, baud)
        except Exception as e:
            print(f"[等待] 串口打不开（{e}），2s 后重试", flush=True)
            time.sleep(2.0)
            continue
        buf = b""
        try:
            while True:
                data = s.read(128)
                if data:
                    buf += data
                    text = buf.decode("ascii", errors="replace")
                    if "READY" in text:
                        return s
                    buf = buf[-256:]
                else:
                    time.sleep(poll)
        except Exception as e:
            print(f"[等待] 串口异常（{e}），重新打开", flush=True)
            try:
                s.close()
            except Exception:
                pass
            time.sleep(0.5)


def run_one(round_no, args):
    tag = f"reset{round_no:02d}"
    cmd = [PY, os.path.join(HERE, "runner.py"), "--tag", tag]
    if args.window:
        cmd.append("--window")
    if args.recalib:
        cmd.append("--recalib")
    print(f"\n[第 {round_no} 轮] 启动 {' '.join(cmd)}", flush=True)
    t0 = time.time()
    rc = subprocess.call(cmd, cwd=HERE)
    print(f"[第 {round_no} 轮] 结束，返回码 {rc}，耗时 {time.time()-t0:.1f}s", flush=True)
    return rc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=C.PORT)
    ap.add_argument("--baud", type=int, default=C.BAUD)
    ap.add_argument("--test", action="store_true", help="不等 READY，直接跑一轮自测")
    ap.add_argument("--once", action="store_true", help="只跑一轮后退出")
    ap.add_argument("--window", action="store_true", help="每轮显示实时窗口")
    ap.add_argument("--recalib", action="store_true", help="每轮强制重新标定（正常不用）")
    args = ap.parse_args()

    print("=" * 62)
    print("激光指向系统 · 复位触发模式（精锁档）")
    print("  按一次 STM32 RESET 键 = 跑一轮识别与指向；结束后可再按，反复演示")
    print("  确认：激光常亮、A4 完整入画、COM7 已连接、无其它程序占用相机")
    print("=" * 62)

    if args.test:
        print("\n[自测] 跳过 READY 等待，直接执行一轮完整流程")
        return 0 if run_one(1, args) == 0 else 1

    n = 0
    while True:
        s = wait_ready(args.port, args.baud)
        if s is None:
            break
        try:
            s.close()          # 关键：把 COM7 让给 runner.py
        except Exception:
            pass
        time.sleep(0.15)
        n += 1
        run_one(n, args)
        print(f"\n[就绪] 第 {n} 轮完成，再按 RESET 键可开始第 {n+1} 轮", flush=True)
        if args.once:
            break
        # 清掉 runner 期间固件堆积的 OK 回显，避免干扰下一轮
        try:
            t = open_port(args.port, args.baud)
            t.close()
        except Exception:
            pass
        time.sleep(0.3)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n已停止守护程序")
        sys.exit(0)
