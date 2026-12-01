#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线诊断：首解误差来自逆映射模型，还是来自舵机重复性？

用保存的标定样本，对不同 (k, 带宽) 的局部模型计算：
  1) 目标像素 -> inverse 得角度 -> forward 回像素 的往返误差（纯模型误差）
  2) 每个目标到最近标定样本的像素距离（外推程度）
  3) 标定点自身的自拟合残差（与留一残差对照）
"""
import glob
import os
import sys

import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import config as C
import io_u
import mapping

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(HERE, C.CALIB_FILE)


def main():
    obj = io_u.load_json(CALIB)
    samples = obj["samples"]
    runs = sorted(glob.glob(io_u.data_path("验收_*.json")))
    if not runs:
        print("没有验收数据")
        return 2
    rep = io_u.load_json(runs[-1])
    targets = [s["center"] for s in rep["shapes"]]
    print(f"标定样本 {len(samples)} 个，取自 {os.path.basename(CALIB)}")
    print(f"验收数据 {os.path.basename(runs[-1])}，目标 {len(targets)} 个\n")

    for k, bw in ((14, 9.0), (10, 6.0), (8, 4.5), (6, 3.5), (9, 2.5)):
        m = mapping.LocalMap(samples, k=k, bandwidth=bw)
        rt, self_err, near = [], [], []
        for (y, p, x, yy) in samples:
            px, py, _, _ = m.forward(y, p)
            self_err.append(np.hypot(px - x, py - yy))
        for tx, ty in targets:
            (ay, ap), d0 = m.inverse(tx, ty)
            bx, by, _, _ = m.forward(ay, ap)
            rt.append(np.hypot(bx - tx, by - ty))
            near.append(d0)
        print(f"k={k:2d} bw={bw:4.1f}  自拟合 RMS {np.sqrt(np.mean(np.square(self_err))):5.2f}px"
              f"  往返 RMS {np.sqrt(np.mean(np.square(rt))):5.2f}px"
              f"  往返最大 {np.max(rt):5.2f}px  最近样本均值 {np.mean(near):5.1f}px")
    print("\n注：留一残差排除了查询点自身，会显著高估实际使用时的模型误差；")
    print("    实际 inverse/forward 查询包含最近样本，应参考「往返 RMS」。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
