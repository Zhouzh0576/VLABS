#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""映射算法对比（离线，不接硬件）

对比三种模型在两个场景下的表现：
  A 光滑且近似二次可表   —— 检验「新方案是否无谓牺牲精度」
  B 含透视 tan / 径向畸变 / 舵机低频非线性 —— 更接近真实系统
模型：
  1) 全局二次曲面 + 牛顿求逆 + box 裁剪（旧实现）
  2) 局部加权一阶
  3) 局部加权二次（本系统采用）

另外单独量化旧实现 clamp_to_box 造成的边角固定偏差。
"""
import sys

import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import config as C
import mapping


def truth(y, p, distorted):
    a, b = np.deg2rad(y * 0.8), np.deg2rad(p * 0.8)
    x = 640.0 + 700.0 * np.tan(a) - 4.0 * p + 0.08 * y * p
    yy = 360.0 + 620.0 * np.tan(b) + 2.0 * y - 0.03 * y * y
    if distorted:
        dx, dy = (x - 640.0) / 640.0, (yy - 360.0) / 360.0
        r2 = dx * dx + dy * dy
        x += 0.10 * r2 * (x - 640.0)           # 相机径向畸变（三次项，边缘约 10%）
        yy += 0.08 * r2 * (yy - 360.0)
        x += 8.0 * np.sin(np.deg2rad(y * 4.0))  # 舵机低频非线性
        yy += 6.0 * np.cos(np.deg2rad(p * 3.5))
    return x, yy


def quad_fit(samples):
    a = np.asarray(samples, float)
    X = np.column_stack([a[:, 0], a[:, 1], a[:, 0] ** 2, a[:, 1] ** 2,
                         a[:, 0] * a[:, 1], np.ones(len(a))])
    return (np.linalg.lstsq(X, a[:, 2], rcond=None)[0],
            np.linalg.lstsq(X, a[:, 3], rcond=None)[0])


def quad_pred(c, y, p):
    f = np.array([y, p, y * y, p * p, y * p, 1.0])
    return float(c[0] @ f), float(c[1] @ f)


def quad_jac(c, y, p):
    return np.array([[c[0][0] + 2 * c[0][2] * y + c[0][4] * p,
                      c[0][1] + 2 * c[0][3] * p + c[0][4] * y],
                     [c[1][0] + 2 * c[1][2] * y + c[1][4] * p,
                      c[1][1] + 2 * c[1][3] * p + c[1][4] * y]])


def quad_solve_clamped(c, tx, ty, box, start):
    """复现旧 solve()：牛顿迭代后 clamp_to_box。"""
    y0, y1, p0, p1 = box
    y, p = float(start[0]), float(start[1])
    for _ in range(12):
        x, yy = quad_pred(c, y, p)
        e = np.array([tx - x, ty - yy])
        if np.hypot(*e) < 0.5:
            break
        try:
            d = np.linalg.solve(quad_jac(c, y, p), e)
        except np.linalg.LinAlgError:
            break
        y = float(np.clip(y + np.clip(d[0], -12, 12), -50, 50))
        p = float(np.clip(p + np.clip(d[1], -12, 12), -50, 50))
    return float(np.clip(y, y0 + 0.5, y1 - 0.5)), float(np.clip(p, p0 + 0.5, p1 - 0.5))


def evaluate(distorted, label):
    ys = np.linspace(-6, 36, C.GRID_N)
    ps = np.linspace(-41, -11, C.GRID_N)
    samples = [(float(y), float(p), *truth(y, p, distorted)) for p in ps for y in ys]
    c = quad_fit(samples)
    l1 = mapping.LocalMap(samples, degree=1)
    l2 = mapping.LocalMap(samples, degree=2)
    box = (min(ys), max(ys), min(ps), max(ps))

    print(f"\n{'=' * 62}\n场景 {label}\n{'=' * 62}")
    print("样本内拟合残差 (px):")
    for name, fn in [("全局二次曲面(旧)", lambda y, p: quad_pred(c, y, p)),
                     ("局部加权一阶  ", lambda y, p: l1.forward(y, p)[:2]),
                     ("局部加权二次(新)", lambda y, p: l2.forward(y, p)[:2])]:
        e = [np.hypot(*np.subtract(fn(y, p), truth(y, p, distorted)))
             for y, p, _, _ in samples]
        print(f"  {name}: RMS {np.sqrt(np.mean(np.square(e))):6.2f}  "
              f"最大 {np.max(e):6.2f}")
    print(f"  新方案留一交叉验证: RMS {l2.residuals()['rms']:.2f} px")

    # 凸包外目标
    rng = np.random.default_rng(7)
    outer = [(y, p, *truth(y, p, distorted)) for y, p in
             ((float(rng.uniform(-12, 42)), float(rng.uniform(-47, -5))) for _ in range(400))
             if y < -6 or y > 36 or p < -41 or p > -11][:60]
    print(f"范围外目标 ({len(outer)} 个) 的开环解算误差 (px):")
    for name, fn in [("全局二次曲面+clamp(旧)", None),
                     ("局部加权二次(新)  ", "l2")]:
        errs = []
        for y, p, tx, ty in outer:
            if fn is None:
                ay, ap = quad_solve_clamped(c, tx, ty, box, (15, -26))
                px, py = quad_pred(c, ay, ap)
            else:
                (ay, ap), _ = l2.inverse(tx, ty)
                px, py, _, _ = l2.forward(ay, ap)
            errs.append(np.hypot(px - tx, py - ty))
        print(f"  {name}: RMS {np.sqrt(np.mean(np.square(errs))):6.2f}  "
              f"平均 {np.mean(errs):6.2f}  最大 {np.max(errs):6.2f}")
    return l2


def main():
    evaluate(False, "A：光滑、近似二次可表（对照）")
    lm = evaluate(True, "B：含透视/径向畸变/舵机非线性（接近真实）")
    print("\n结论：场景 A 下全局二次曲面最优（映射本就二次可表）；")
    print("      场景 B 下高阶与局部非线性使全局模型失配，局部加权二次更稳，")
    print("      且旧实现的 box 裁剪额外带来边角固定偏差。")
    print("      真实系统的裁决以实机标定样本的留一残差与指向误差为准。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
