#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""探测 UVC 相机的自动曝光/曝光参数，恢复被写坏的亮度。"""
import sys
import time

import cv2

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass


def brightness(cap, n=20):
    vals = []
    for _ in range(n):
        ok, f = cap.read()
        if ok and f is not None:
            vals.append(float(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY).mean()))
    return (max(vals), sum(vals) / len(vals)) if vals else (0, 0)


def main():
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    print("初始:", brightness(cap))

    for ae in (0.75, 1.0, 0.0, 0.25, -1.0):
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, ae)
        time.sleep(0.4)
        mx, mean = brightness(cap, 25)
        print(f"AUTO_EXPOSURE={ae:>5} -> 亮度 max={mx:.1f} mean={mean:.1f}  "
              f"回读={cap.get(cv2.CAP_PROP_AUTO_EXPOSURE):.2f}")

    for exp in (-3.0, -5.0, -6.0, -7.0, 0.0, 100.0):
        cap.set(cv2.CAP_PROP_EXPOSURE, exp)
        time.sleep(0.4)
        mx, mean = brightness(cap, 20)
        print(f"EXPOSURE={exp:>6} -> 亮度 max={mx:.1f} mean={mean:.1f}  "
              f"回读={cap.get(cv2.CAP_PROP_EXPOSURE):.2f}")
    cap.release()


if __name__ == "__main__":
    main()
