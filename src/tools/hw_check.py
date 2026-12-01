#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""硬件自检：相机 / 画面 / 串口回显。只做探测，不改变系统状态（除非显式 --pose）。

    python hw_check.py
    python hw_check.py --pose 15 -26     # 顺带下发一个姿态，检查激光与轴交换
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "验收数据")
os.makedirs(OUT, exist_ok=True)


def imwrite_u(path, img, ext=".png"):
    """OpenCV 在 Windows 上不支持非 ASCII 路径，imwrite 会静默返回 False。
    统一改用 imencode + 二进制写文件。"""
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        raise RuntimeError(f"图像编码失败: {path}")
    with open(path, "wb") as fh:
        fh.write(buf.tobytes())
    return True


def imread_u(path):
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def camera_names():
    try:
        from pygrabber.dshow_graph import FilterGraph
        return FilterGraph().get_input_devices()
    except Exception as e:
        print(f"[相机] 无法枚举设备名（{type(e).__name__}），改用索引")
        return []


def open_camera(prefer="general", width=1280, height=720):
    names = camera_names()
    print(f"[相机] 设备列表: {names}")
    order = [i for i, n in enumerate(names) if prefer.lower() in n.lower()]
    order += [i for i in range(len(names)) if i not in order]
    if not order:
        order = list(range(4))
    for idx in order:
        cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        frame = None
        for _ in range(15):
            ok, f = cap.read()
            if ok and f is not None and f.mean() > 1:
                frame = f
        if frame is None:
            cap.release()
            continue
        label = names[idx] if idx < len(names) else str(idx)
        print(f"[相机] 打开 [{idx}] {label}  {frame.shape[1]}x{frame.shape[0]}")
        return cap, label, frame
    return None, None, None


def describe(frame, tag):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    b, g, r = cv2.split(frame.astype(np.int16))
    redness = r - np.maximum(g, b)
    print(f"[{tag}] 尺寸 {frame.shape[1]}x{frame.shape[0]}  亮度均值 {gray.mean():.1f} "
          f"暗像素(<60) {np.mean(gray < 60) * 100:.1f}%  "
          f"红优势像素(>18) {np.mean(redness > 18) * 100:.2f}%")
    thr = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                cv2.THRESH_BINARY_INV, 51, 7)
    cnts, _ = cv2.findContours(thr, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    quads = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < frame.shape[0] * frame.shape[1] * 0.05:
            continue
        peri = cv2.arcLength(c, True)
        ap = cv2.approxPolyDP(c, 0.02 * peri, True)
        if len(ap) == 4 and cv2.isContourConvex(ap):
            pts = ap.reshape(4, 2).astype(float)
            w = np.linalg.norm(pts[0] - pts[1])
            h = np.linalg.norm(pts[1] - pts[2])
            quads.append((round(a), round(w), round(h)))
    print(f"[{tag}] 大四边形候选（面积, 宽, 高）: {quads[:6]}")
    return quads


def serial_check(port, pose):
    try:
        import serial
    except ImportError:
        print("[串口] 未安装 pyserial")
        return
    try:
        s = serial.Serial(port, 115200, timeout=0.5)
    except Exception as e:
        print(f"[串口] 打开 {port} 失败: {e}")
        return
    time.sleep(0.3)
    s.reset_input_buffer()
    if pose is not None:
        yaw, pitch = pose
        # 物理接线：Y 通道 -> 俯仰(PA0)，P 通道 -> 偏航(PA1)，故软件交换
        cmd = f"Y{pitch:.2f} P{yaw:.2f}\n"
        s.write(cmd.encode("ascii"))
        s.flush()
        print(f"[串口] 已下发 {cmd.strip()}  (yaw={yaw}, pitch={pitch})")
        time.sleep(0.8)
    else:
        print("[串口] 只读模式，未下发指令")
    buf = b""
    t0 = time.time()
    while time.time() - t0 < 1.0:
        d = s.read(256)
        if d:
            buf += d
        else:
            time.sleep(0.05)
    print(f"[串口] 回显: {buf!r}")
    s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM7")
    ap.add_argument("--pose", nargs=2, type=float, default=None,
                    metavar=("YAW", "PITCH"))
    ap.add_argument("--prefer", default="general")
    args = ap.parse_args()

    cap, label, frame = open_camera(args.prefer)
    if cap is None:
        print("[相机] 打不开，检查是否被其他程序占用")
        return 2
    path = os.path.join(OUT, "_hw_frame.png")
    imwrite_u(path, frame)
    print(f"[相机] 已保存 {path}")
    describe(frame, "画面")

    if args.pose is not None:
        # 下发后再拍一张，便于对比激光位置
        serial_check(args.port, args.pose)
        time.sleep(0.5)
        f2 = None
        for _ in range(8):
            ok, f2 = cap.read()
            if not ok:
                f2 = None
        if f2 is not None:
            p2 = os.path.join(OUT, "_hw_pose.png")
            imwrite_u(p2, f2)
            describe(f2, "下发后")
            print(f"[相机] 已保存 {p2}")
    else:
        serial_check(args.port, None)
    cap.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
