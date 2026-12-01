#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""舵机死区 / 回差实测：小角度阶梯正走一遍再反走一遍，记录光斑位置。

用于回答：闭环里 13px 误差解出的 0.3~0.6deg 指令，舵机到底动不动？
"""
import math
import sys
import time

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import vision
from capture import Camera
from motion import Gimbal

HOME = (18.0, -21.0)
STEPS = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 0.8, 0.6, 0.4, 0.2, 0.0]


def main():
    gim = Gimbal()
    cam = Camera()
    poses = [HOME, (HOME[0] + 6, HOME[1] + 3), (HOME[0] - 6, HOME[1] - 3)]
    bg, _ = vision.build_background(cam, gim, poses)
    print(f"\n{'yaw':>7} {'x':>8} {'y':>8} {'本次位移':>9}  {'方向':<6}")
    prev = None
    rows = []
    for i, ds in enumerate(STEPS):
        y = HOME[0] + ds
        gim.jump(y, HOME[1], settle=0.55)
        f = cam.median(n=3)
        pt = vision.laser_center(f, bg)
        if pt is None:
            print(f"{y:7.2f}  光斑丢失")
            rows.append((y, None))
            continue
        d = math.hypot(pt[0] - prev[0], pt[1] - prev[1]) if prev else 0.0
        direction = "去程" if i <= 5 else "回程"
        print(f"{y:7.2f} {pt[0]:8.1f} {pt[1]:8.1f} {d:9.1f}  {direction:<6}")
        rows.append((y, pt))
        prev = pt
    gim.jump(*HOME)
    cam.release()
    gim.close()

    # 同一角度去程/回程的位置差 = 回差
    print("\n同角度去程 vs 回程（回差）:")
    for k in range(1, 5):
        a = rows[k][1]
        b = rows[10 - k][1]
        if a and b:
            print(f"  yaw={rows[k][0]:.1f}: {math.hypot(a[0]-b[0], a[1]-b[1]):.1f} px")
    return 0


if __name__ == "__main__":
    sys.exit(main())
