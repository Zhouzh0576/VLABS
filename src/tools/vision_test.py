#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证视觉模块：用已采集的真实帧检查 A4 锁定、底图、图形、光斑定位。

    python vision_test.py
"""
import os
import sys

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import io_u
import vision


def main():
    names = [f"_diff_{k}.png" for k in range(3)]
    paths = [io_u.data_path(n) for n in names]
    missing = [p for p in paths if not os.path.exists(p)]
    if missing:
        print(f"缺帧，请先运行 diff_verify.py: {missing}")
        return 2
    frames = [io_u.imread(p) for p in paths]

    bg = np.min(np.stack(frames), axis=0).astype(np.uint8)
    quad = vision.find_paper(bg, debug=True)
    if quad is None:
        print("[纸面] 锁定失败")
        return 3
    print(f"[纸面] 四角: {np.round(quad, 1).tolist()}")
    w = 0.5 * (np.linalg.norm(quad[1] - quad[0]) + np.linalg.norm(quad[2] - quad[3]))
    h = 0.5 * (np.linalg.norm(quad[3] - quad[0]) + np.linalg.norm(quad[2] - quad[1]))
    print(f"[纸面] 宽 {w:.0f}px 高 {h:.0f}px  比例 {max(w,h)/min(w,h):.3f}  "
          f"1px≈{297.0/w:.3f}mm")

    mask = vision.paper_mask(quad, bg.shape, shrink=6)
    shapes, sm = vision.find_shapes(bg, quad)
    print(f"\n[图形] 检出 {len(shapes)} 个:")
    for i, s in enumerate(shapes, 1):
        print(f"   {i}: ({s['center'][0]:7.1f},{s['center'][1]:7.1f}) "
              f"面积 {s['area']:6.0f} 半径 {s['radius']:.1f}")

    print("\n[光斑] 背景减法定位:")
    prev = None
    for k, f in enumerate(frames):
        pt, mode = vision.laser_center(f, bg, hint=prev, return_info=True)
        print(f"   帧{k}: {pt}  方式={mode}")
        prev = pt
        vis = vision.overlay(f, quad, shapes, spot=pt, current=k + 1,
                             info=f"frame {k} / {mode}",
                             err=None)
        io_u.imwrite(io_u.data_path(f"_vision_check_{k}.png"), vis)

    io_u.imwrite(io_u.data_path("_vision_bg.png"),
                 vision.overlay(bg, quad, shapes, info="static background (no laser)"))
    io_u.imwrite(io_u.data_path("_vision_mask.png"), sm)
    print(f"\n诊断图已存到 {io_u.DATA_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
