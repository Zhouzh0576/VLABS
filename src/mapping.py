# -*- coding: utf-8 -*-
"""角度 <-> 像素 映射（全部重写）

旧方案的问题
------------
把 (yaw,pitch) -> (x,y) 拟合成一个全局二次曲面，再牛顿迭代求逆，最后把解
硬裁剪到采样 box 内。三处硬伤：
  * 真实映射是「舵机非线性 + 二轴机械耦合 + 透视投影」的复合，
    本质是有理函数，6 参数二次曲面在整张纸上拟合残差必然大（旧文件 25/21px）；
  * 牛顿迭代的 Jacobian 来自这个错模型，修正方向本身就有偏；
  * clamp_to_box 把边角目标的解直接裁到边界，产生 29~47px 的系统性固定偏差
    （旧 README 里"目标4 总是偏差大"的真正原因，不是所谓"模型外推"）。

新方案：局部加权仿射（LWR / LOESS）
------------
在查询点邻域内用 k 个近邻样本拟合一个**局部一阶**映射，高斯核加权 + IRLS
鲁棒化。一阶模型在局部足够精确，且：
  * 采样点处近似插值，不需要全局假设；
  * 边界外是一阶线性外推，温和可控，不需要裁剪；
  * 线性部分就是数值 Jacobian，闭环修正方向可靠；
  * 反向再做一次同样的局部回归（在像素空间取近邻），一步直接得到角度，
    完全没有迭代、发散、初值敏感的问题；
  * 个别离群采样点只影响局部，不会像最小二乘全局拟合那样拖垮整个模型。
"""
import json
import math
import os
import time

import numpy as np

import config as C


class LocalMap:
    def __init__(self, samples, k=C.LWR_K, bandwidth=C.LWR_BANDWIDTH, degree=2):
        """samples: [(yaw, pitch, x, y), ...]

        degree=2（默认）：局部加权二次回归。既保留「局部、不外推裁剪、可一步求逆」
        的特性，又具备二阶表达力；在光滑映射上可做到与全局二次相当，
        在含局部畸变/量化台阶的真实数据上明显更稳。
        """
        a = np.asarray(samples, float)
        if a.ndim != 2 or a.shape[1] != 4 or len(a) < C.MIN_SAMPLES:
            raise ValueError(f"样本不足或格式错误: {a.shape}")
        self.A = a[:, :2].copy()          # 角度
        self.Q = a[:, 2:].copy()          # 像素
        self.degree = int(degree)
        self.k = min(max(k, 9 if self.degree == 2 else 6), len(a))
        self.bw = float(bandwidth)
        # 自适应带宽：以「最近邻样本间距」为尺度，避免硬编码带宽在不同网格密度下失效
        self.step_deg, self.step_px = self._typical_step()
        self.fingerprint = None
        self.rms = None

    def _typical_step(self):
        def nn_step(P):
            d = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=2)
            np.fill_diagonal(d, np.inf)
            return float(np.median(d.min(axis=1)))
        return nn_step(self.A), nn_step(self.Q)

    # ------------------------------------------------------------ 内部
    @staticmethod
    def _design(P, degree):
        P = np.atleast_2d(np.asarray(P, float))
        y, p = P[:, 0], P[:, 1]
        if degree == 2:
            return np.column_stack([y * y, p * p, y * p, y, p, np.ones(len(P))])
        return np.column_stack([y, p, np.ones(len(P))])

    @staticmethod
    def _jacobian(beta, q, degree):
        """局部模型的解析雅可比 dpixel/dangle (2x2)。"""
        y, p = float(q[0]), float(q[1])
        if degree == 2:
            D = np.array([[2 * y, 0.0, p, 1.0, 0.0, 0.0],
                          [0.0, 2 * p, y, 0.0, 1.0, 0.0]])
        else:
            D = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        return (D @ beta).T

    @staticmethod
    def _wls(X, Y, w, reg=C.LWR_REG):
        """加权最小二乘，返回系数 (n_feature x 2)。"""
        WX = X * w[:, None]
        M = X.T @ WX + reg * np.eye(X.shape[1])
        try:
            return np.linalg.solve(M, X.T @ (Y * w[:, None]))
        except np.linalg.LinAlgError:
            return np.linalg.lstsq(M, X.T @ (Y * w[:, None]), rcond=None)[0]

    def _neighbors(self, P, q, exclude=None):
        d = np.linalg.norm(P - np.asarray(q, float), axis=1)
        if exclude is not None:
            d[exclude] = np.inf
        idx = np.argsort(d)[:self.k]
        return idx, d[idx]

    def _local_fit(self, P, Y, q, bandwidth, huber_iters=2, exclude=None):
        idx, dist = self._neighbors(P, q, exclude=exclude)
        Xs, Ys = P[idx], Y[idx]
        X = self._design(Xs, self.degree)
        sigma = max(bandwidth, float(dist[-1]) * 0.6, 1e-3)
        w = np.exp(-0.5 * (dist / sigma) ** 2) + 1e-6
        beta = self._wls(X, Ys, w)
        for _ in range(huber_iters):
            resid = np.linalg.norm(Ys - X @ beta, axis=1)
            scale = max(float(np.median(resid)) * 1.4826, 8.0)
            h = np.clip(scale * 1.345 / np.maximum(resid, 1e-6), 0.15, 1.0)
            beta = self._wls(X, Ys, w * h)
        J = self._jacobian(beta, q, self.degree)
        return beta, J, float(dist[0])

    # ------------------------------------------------------------ 查询
    def forward(self, yaw, pitch, exclude=None):
        """角度 -> (像素, 局部雅可比 2x2, 到最近样本的距离)"""
        q = [yaw, pitch]
        beta, J, d0 = self._local_fit(self.A, self.Q, q,
                                      min(self.bw, self.step_deg * 2.2),
                                      exclude=exclude)
        xy = (self._design(q, self.degree) @ beta)[0]
        return float(xy[0]), float(xy[1]), J, d0

    def inverse(self, x, y):
        """像素 -> (角度, 到最近样本像素距离)，一步解出，无迭代无裁剪。"""
        q = [x, y]
        beta, _, d0 = self._local_fit(self.Q, self.A, q, self.step_px * 2.2)
        ang = (self._design(q, self.degree) @ beta)[0]
        return (float(np.clip(ang[0], -C.ANGLE_LIMIT, C.ANGLE_LIMIT)),
                float(np.clip(ang[1], -C.ANGLE_LIMIT, C.ANGLE_LIMIT))), d0

    # ------------------------------------------------------------ 在线增量
    def add_observation(self, yaw, pitch, x, y):
        """把一个「下发角度 -> 实测光斑」的新样本并入模型。

        每个目标闭环收敛后调用：这些点在目标附近、且是停稳后的真实读数，
        比网格采样更可信，能让后续目标的逆映射首解更准。
        """
        self.A = np.vstack([self.A, [float(yaw), float(pitch)]])
        self.Q = np.vstack([self.Q, [float(x), float(y)]])
        self.k = min(max(self.k, 9 if self.degree == 2 else 6), len(self.A))
        return len(self.A)

    # ------------------------------------------------------------ 评估
    def residuals(self):
        """留一交叉验证残差：评估时排除样本自身，避免自拟合的乐观偏差。"""
        errs = []
        for i, ((y, p), (x, yy)) in enumerate(zip(self.A, self.Q)):
            px, py, _, _ = self.forward(y, p, exclude=i)
            errs.append(math.hypot(px - x, py - yy))
        e = np.array(errs)
        self.rms = float(np.sqrt(np.mean(e ** 2)))
        return {"rms": self.rms, "max": float(e.max()),
                "median": float(np.median(e)), "n": int(len(e))}

    # ------------------------------------------------------------ 持久化
    def save(self, path, quad, home):
        q = np.asarray(quad, float)
        obj = {
            "version": 2,
            "method": "locally-weighted-quadratic" if self.degree == 2
                      else "locally-weighted-affine",
            "degree": self.degree,
            "k": self.k, "bandwidth_deg": self.bw,
            "samples": np.column_stack([self.A, self.Q]).tolist(),
            "fingerprint": q.tolist(),
            "home": list(home),
            "metrics": self.residuals(),
            "stamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(obj, fh, ensure_ascii=False, indent=2)
        return obj

    @classmethod
    def load(cls, path, quad=None, max_shift=25.0):
        if not os.path.exists(path):
            return None
        with open(path, encoding="utf-8") as fh:
            obj = json.load(fh)
        fp = np.asarray(obj.get("fingerprint"), float)
        if quad is not None and fp.size == 8:
            shift = float(np.mean(np.linalg.norm(np.asarray(quad, float) - fp, axis=1)))
            if shift > max_shift:
                print(f"[映射] 场景已变（四角平均偏移 {shift:.0f}px > {max_shift:.0f}px），旧模型作废")
                return None
            print(f"[映射] 复用旧模型（四角偏移 {shift:.1f}px）")
        m = cls(obj["samples"], k=obj.get("k", C.LWR_K),
                bandwidth=obj.get("bandwidth_deg", C.LWR_BANDWIDTH),
                degree=obj.get("degree", 2))
        m.fingerprint = fp
        m.rms = obj.get("metrics", {}).get("rms")
        print(f"[映射] 载入 {len(m.A)} 个样本，留一残差 RMS {m.rms:.1f}px")
        return m
