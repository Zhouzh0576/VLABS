#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证核心假设：移动激光后做帧差，静止的印刷图形应完全消失，只剩激光的两个位置。

    python diff_verify.py
"""
import os
import sys
import time

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

from hw_check import open_camera, imwrite_u, OUT
import serial

POSES = [(15.0, -26.0), (21.0, -26.0), (15.0, -20.0)]


def median_frame(cap, n=5):
    fs = []
    for _ in range(n):
        ok, f = cap.read()
        if ok and f is not None:
            fs.append(f)
    if not fs:
        return None
    return np.median(np.stack(fs), axis=0).astype(np.uint8)


def blobs(diff_gray, thr=22, min_area=30):
    m = (diff_gray > thr).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, ce = cv2.connectedComponentsWithStats(m, 8)
    out = []
    for i in range(1, n):
        a = int(st[i][4])
        if a >= min_area:
            out.append((a, round(float(ce[i][0]), 1), round(float(ce[i][1]), 1),
                        int(st[i][2]), int(st[i][3])))
    return sorted(out, reverse=True)


def main():
    cap, _, _ = open_camera()
    if cap is None:
        return 2
    s = serial.Serial("COM7", 115200, timeout=0.3)
    time.sleep(0.3)
    frames = []
    for k, (yaw, pitch) in enumerate(POSES):
        s.write(f"Y{pitch:.2f} P{yaw:.2f}\n".encode("ascii"))
        s.flush()
        time.sleep(1.0)
        f = median_frame(cap)
        if f is None:
            print("读帧失败")
            break
        frames.append(f)
        imwrite_u(os.path.join(OUT, f"_diff_{k}.png"), f)
        print(f"[{k}] yaw={yaw:+.0f} pitch={pitch:+.0f} 已存帧 {f.shape}")
    s.close()
    cap.release()

    if len(frames) < 2:
        return 3
    for i in range(1, len(frames)):
        d = cv2.absdiff(frames[i], frames[i - 1]).max(axis=2)
        bs = blobs(d)
        print(f"\n差分 {i-1}→{i}: 最大 {d.max()}，>22 的像素 {int((d > 22).sum())}")
        print(f"  连通域(面积, cx, cy, w, h) 前8: {bs[:8]}")
        imwrite_u(os.path.join(OUT, f"_diffmap_{i-1}{i}.png"), d)
    # 静止图形消除验证：min(f0,f1) 应把激光擦掉
    static = np.minimum(frames[0], frames[1])
    imwrite_u(os.path.join(OUT, "_diff_static.png"), static)
    print(f"\n合成静态帧已存（应无激光）: {OUT}/_diff_static.png")


if __name__ == "__main__":
    sys.exit(main())
