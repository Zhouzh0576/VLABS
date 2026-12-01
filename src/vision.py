# -*- coding: utf-8 -*-
"""视觉算法（全部重写）

核心思想：不靠颜色猜哪个亮点是激光，而是用「运动」把它分离出来。

  1. 让激光停在不同位置各拍一帧，逐像素取最小值 -> 静态底图 bg。
     激光在任一像素上至多出现于一帧，取 min 后必然被擦掉；
     印刷图形每帧都在，完整保留。红色散射光晕同样被擦掉。
  2. 任意新帧 f 的正向背景差 fg = max(0, f - bg) 里只剩激光。
     静止的粉红方块、白桌面反光、线缆全部为 0。
  3. 激光定位用「三通道同时增亮」的白核（fg.min(axis=2)），
     红色光晕只在 R 通道增亮，天然被抑制；白核取最小外接圆圆心做亚像素中心。
  4. 图形识别直接在 bg 上做，激光压住某个图形也不会漏检。

因此系统不需要：色相阈值调参、硬编码排除坐标、三位置投票、遮挡例外规则、
以及「预测门限防跳斑」的复杂状态机。
"""
import cv2
import numpy as np

import config as C


# ================================================================ A4 纸面
def _order_corners(pts):
    """按 左上/右上/右下/左下 排序。"""
    p = np.asarray(pts, float).reshape(4, 2)
    s = p.sum(axis=1)
    d = np.diff(p, axis=1).ravel()
    return np.array([p[np.argmin(s)], p[np.argmin(d)],
                     p[np.argmax(s)], p[np.argmax(d)]], float)


def _quad_ok(q, shape):
    """几何校验：凸、面积够、边长比接近 A4、内角不像细长条。"""
    if not cv2.isContourConvex(q.astype(np.float32)):
        return False
    area = abs(cv2.contourArea(q.astype(np.float32)))
    if area < shape[0] * shape[1] * C.PAPER_AREA_FRAC:
        return False
    e = [float(np.linalg.norm(q[(i + 1) % 4] - q[i])) for i in range(4)]
    w = 0.5 * (e[0] + e[2])
    h = 0.5 * (e[1] + e[3])
    if min(w, h) < 120 or min(e) < 0.35 * max(e):
        return False
    ratio = max(w, h) / max(min(w, h), 1.0)
    return C.PAPER_RATIO_MIN < ratio < C.PAPER_RATIO_MAX


def find_paper(frame, debug=False):
    """从暗纸/亮桌面的强对比里锁定 A4 四边形，返回 4x2 角点。"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (7, 7), 0)
    _, th = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    m = cv2.morphologyEx(th, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = sorted(cnts, key=cv2.contourArea, reverse=True)[:6]

    for c in cnts:
        hull = cv2.convexHull(c)
        peri = cv2.arcLength(hull, True)
        for eps in (0.008, 0.012, 0.018, 0.025, 0.035, 0.05, 0.07):
            ap = cv2.approxPolyDP(hull, eps * peri, True)
            if len(ap) != 4:
                continue
            q = _order_corners(ap)
            if _quad_ok(q, frame.shape[:2]):
                if debug:
                    print(f"[纸面] eps={eps} 面积={cv2.contourArea(q.astype(np.float32)):.0f}")
                return q
    # 回退：最大轮廓的最小外接矩形
    if cnts and cv2.contourArea(cnts[0]) > frame.shape[0] * frame.shape[1] * 0.12:
        rect = cv2.minAreaRect(cnts[0])
        q = _order_corners(cv2.boxPoints(rect))
        if _quad_ok(q, frame.shape[:2]):
            return q
    return None


def paper_mask(quad, shape, shrink=6):
    m = np.zeros(shape[:2], np.uint8)
    q = np.round(quad).astype(np.int32)
    cv2.fillPoly(m, [q], 255)
    if shrink > 0:
        m = cv2.erode(m, np.ones((shrink * 2 + 1,) * 2, np.uint8))
    return m


# ================================================================ 静态底图
def build_background(cam, gimbal, poses, settle=C.BG_SETTLE, n=5, on_tick=None):
    """在若干不同姿态各采一帧，逐像素取最小值得到无激光底图。

    防呆：相机偶发的全黑帧（自动曝光切换 / 驱动缓冲）一旦进入 min 会把
    整幅底图拉黑，必须先按亮度筛掉再重采。
    """
    import time
    frames = []
    for k, (yaw, pitch) in enumerate(poses):
        # 底图姿态只负责让激光错开位置，不参与指向解算，也不决定到位精度：
        # 直接全速单步下发，省掉 S 曲线时间（用户要求压缩非精度耗时）。
        gimbal.jump(yaw, pitch, settle=settle)
        if on_tick is not None:      # 启动阶段窗口也保持刷新
            for _ in range(6):
                on_tick()
                time.sleep(0.03)
        f = None
        for retry in range(4):
            cand = cam.median(n=n)
            if cand is not None and float(cand.mean()) >= 30.0:
                f = cand
                break
            time.sleep(0.12)
        if f is None:
            raise RuntimeError(f"背景第 {k} 帧持续全黑，检查相机曝光")
        frames.append(f)
        print(f"[底图] 姿态 {k+1}/{len(poses)}  Y{yaw:+.1f} P{pitch:+.1f} "
              f"亮度 {f.mean():.0f}")
    bg = np.min(np.stack(frames), axis=0).astype(np.uint8)
    gimbal.jump(poses[0][0], poses[0][1], settle=0.2)   # 全速回起点并留够停稳
    return bg, frames


# ================================================================ 激光
def laser_foreground(frame, bg):
    """正向背景差：只有比底图更亮的部分（激光）保留。"""
    d = frame.astype(np.int16) - bg.astype(np.int16)
    return np.clip(d, 0, 255).astype(np.uint8)


def _compact_components(mask, min_area, max_area=6000):
    n, lab, st, ce = cv2.connectedComponentsWithStats(mask, 8)
    out = []
    for i in range(1, n):
        a = int(st[i][4])
        if not (min_area <= a <= max_area):
            continue
        x, y, w, h = (int(st[i][j]) for j in range(4))
        fill = a / max(1, w * h)
        out.append({"area": a, "center": (float(ce[i][0]), float(ce[i][1])),
                    "bbox": (x, y, w, h), "fill": fill, "label": i})
    return out, lab


def laser_center(frame, bg, hint=None, gate=C.LASER_GATE, return_info=False):
    """定位激光亚像素中心。

    首选白核：fg 三通道同时增亮 + 原图过曝 -> 最小外接圆圆心；
    回退：红色光晕的加权质心。
    """
    fg = laser_foreground(frame, bg)
    common = fg.min(axis=2)                       # 三通道共同增量
    white = frame.min(axis=2)                     # 三通道绝对亮度（真白核必须全通道近饱和）
    # 只认「相对底图变亮 且 三通道都接近饱和」的过曝白核。
    # 若只看增量，激光照亮旁边的彩色图形时图形也会变亮，白核连通域被拉大，
    # 最小外接圆圆心就会偏到图形一侧（实测在橙三角/粉方块旁可偏 10~20px）。
    core = ((common > 55) & (white >= 220)).astype(np.uint8) * 255
    core = cv2.morphologyEx(core, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cands, _ = _compact_components(core, C.CORE_MIN_AREA, 500)

    if cands:
        # 物理约束：激光白核外围一定有红色散射光晕，而静止的白桌面 / 胶带 /
        # 反光没有。这是区分「真光斑」与「静态假白核」最可靠的特征；
        # 缺了它，某次曝光波动就可能把白色反光当成激光并一直锁死（实测
        # 曾出现首测误差 251px 且重走位甩不掉）。
        b, g, r = cv2.split(frame.astype(np.int16))
        halo = (r - np.maximum(g, b) > 22).astype(np.uint8)
        halo = cv2.dilate(halo, np.ones((21, 21), np.uint8))
        lit = []
        for c in cands:
            cx, cy = int(round(c["center"][0])), int(round(c["center"][1]))
            if 0 <= cy < halo.shape[0] and 0 <= cx < halo.shape[1] and halo[cy, cx]:
                lit.append(c)
        cands = lit
        if not cands:
            return (None, None) if return_info else None

    if cands:
        pool = [c for c in cands if c["fill"] > 0.30]
        pool = pool or cands
        if hint is not None:
            near = [c for c in pool if np.hypot(c["center"][0] - hint[0],
                                                c["center"][1] - hint[1]) <= gate]
            # 绝不能退回全池：纸外白桌面/线缆一旦被照亮会产生大面积假白核，
            # 退回全池会让光斑瞬间跳到几百像素外（实测毁掉多个已收敛目标）。
            if not near:
                return (None, None) if return_info else None
            pool = near
        best = max(pool, key=lambda c: c["area"])
        x, y, w, h = best["bbox"]
        pad = 6
        x0, x1 = max(0, x - pad), min(frame.shape[1], x + w + pad)
        y0, y1 = max(0, y - pad), min(frame.shape[0], y + h + pad)
        sub = ((core[y0:y1, x0:x1] > 0).astype(np.uint8) * 255)
        cnts, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if cnts:
            c = max(cnts, key=cv2.contourArea)
            (ex, ey), rad = cv2.minEnclosingCircle(c)
            if rad >= 1.0:
                pt = (float(ex) + x0, float(ey) + y0)
                return (pt, "core") if return_info else pt
        pt = best["center"]
        return (pt, "core_centroid") if return_info else pt

    # 回退：只用 R 通道增量，取加权质心
    weight = fg[:, :, 2].astype(np.float32)
    m = (weight > C.LASER_DIFF_THR).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cands, lab = _compact_components(m, 40, 8000)
    if not cands:
        return (None, None) if return_info else None
    pool = cands
    if hint is not None:
        near = [c for c in cands if np.hypot(c["center"][0] - hint[0],
                                             c["center"][1] - hint[1]) <= gate]
        if not near:
            return (None, None) if return_info else None
        pool = near
    best = max(pool, key=lambda c: c["area"])
    x, y, w, h = best["bbox"]
    pad = 12
    x0, x1 = max(0, x - pad), min(frame.shape[1], x + w + pad)
    y0, y1 = max(0, y - pad), min(frame.shape[0], y + h + pad)
    wgt = weight[y0:y1, x0:x1].copy()
    wgt[lab[y0:y1, x0:x1] != best["label"]] = 0
    wgt = wgt ** 2
    tot = float(wgt.sum())
    if tot < 1:
        pt = best["center"]
    else:
        ys, xs = np.mgrid[0:wgt.shape[0], 0:wgt.shape[1]]
        pt = (float((wgt * xs).sum() / tot) + x0, float((wgt * ys).sum() / tot) + y0)
    return (pt, "halo") if return_info else pt


def measure_laser(cam, bg, hint=None, n=3):
    """连续 n 帧测量取中值，进一步压掉单帧噪声。"""
    pts = []
    for _ in range(n):
        f = cam.read()
        if f is None:
            continue
        p = laser_center(f, bg, hint=hint)
        if p is not None:
            pts.append(p)
    if not pts:
        return None
    a = np.array(pts)
    return float(np.median(a[:, 0])), float(np.median(a[:, 1]))


# ================================================================ 印刷图形
def find_shapes(bg, quad, mask=None, expect=C.EXPECT_SHAPES):
    """在「无激光底图」上找彩色图形；返回按阅读顺序排列的中心列表。"""
    hsv = cv2.cvtColor(bg, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv,
                    np.array((0, C.SHAPE_SAT_MIN, C.SHAPE_VAL_MIN), np.uint8),
                    np.array((179, 255, 255), np.uint8))
    if mask is None:
        mask = paper_mask(quad, bg.shape, shrink=C.SHAPE_MARGIN)
    m = cv2.bitwise_and(m, mask)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    q = np.round(quad).astype(np.int32)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if not (C.SHAPE_AREA_MIN <= a <= C.SHAPE_AREA_MAX):
            continue
        (ex, ey), rad = cv2.minEnclosingCircle(c)
        if rad < 7:
            continue
        if cv2.pointPolygonTest(q, (float(ex), float(ey)), True) < C.SHAPE_MARGIN * 0.5:
            continue
        out.append({"center": (float(ex), float(ey)), "area": float(a),
                    "radius": float(rad), "contour": c})
    out.sort(key=lambda d: -d["area"])
    out = out[:expect]
    out.sort(key=lambda d: (round(d["center"][1] / 75.0), d["center"][0]))
    return out, m


# ================================================================ 可视化
def overlay(frame, quad=None, shapes=None, spot=None, current=None,
            info=None, err=None):
    vis = frame.copy()
    if quad is not None:
        cv2.polylines(vis, [np.round(quad).astype(np.int32)], True, (0, 210, 0), 2)
    if shapes:
        for i, s in enumerate(shapes, 1):
            x, y = int(s["center"][0]), int(s["center"][1])
            col = (0, 255, 255) if current == i else (150, 170, 170)
            cv2.drawMarker(vis, (x, y), col, cv2.MARKER_CROSS, 22, 2)
            cv2.putText(vis, str(i), (x + 10, y - 10), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, col, 2, cv2.LINE_AA)
    if spot is not None:
        cv2.circle(vis, (int(spot[0]), int(spot[1])), 14, (0, 0, 255), 2)
        cv2.drawMarker(vis, (int(spot[0]), int(spot[1])), (0, 0, 255),
                       cv2.MARKER_CROSS, 10, 1)
    lines = []
    if current is not None and shapes:
        lines.append(f"target {current}/{len(shapes)}")
    if err is not None:
        lines.append(f"err {err:.1f} px")
    if info:
        lines.append(info)
    for k, txt in enumerate(lines):
        y = 30 + k * 28
        cv2.putText(vis, txt, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.72,
                    (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(vis, txt, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.72,
                    (0, 255, 255), 2, cv2.LINE_AA)
    return vis
