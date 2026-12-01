# -*- coding: utf-8 -*-
"""实时窗口：摄像头画面 + A4 边框 + 8 个图形编号 + 定位轨迹 + 光斑轨迹。

本机 OpenCV 5.1.0 未编译 highgui（cv2.imshow 抛 "function is not implemented"），
因此窗口用 tkinter + Pillow 实现，绘制仍用 cv2 的画线/文字函数（不需要 GUI 后端）。
由独立线程持续从 Camera.latest() 取帧并刷新，主流程只更新状态。
"""
import threading
import time
import tkinter as tk

import cv2
import numpy as np
from PIL import Image, ImageTk

TITLE = "激光指向 · 实时画面与定位轨迹"


class LiveView:
    def __init__(self, cam, title=TITLE, fps=30):
        self.cam = cam
        self.title = title
        self.dt = 1.0 / max(5, fps)
        self._lock = threading.Lock()
        self.root = None
        self.label = None
        self.closed = False
        self.ok = True
        self.st = {
            "quad": None,
            "shapes": [],
            "current": 0,
            "visited": [],
            "spot": None,
            "trail": [],
            "err": None,
            "round": 1,
            "msg": "Initializing...",
        }

    # ------------------------------------------------------------ 状态
    def set(self, **kw):
        with self._lock:
            self.st.update(kw)

    def add_spot(self, p):
        if p is None:
            return
        with self._lock:
            self.st["spot"] = (float(p[0]), float(p[1]))
            self.st["trail"].append((float(p[0]), float(p[1])))
            if len(self.st["trail"]) > 260:
                self.st["trail"] = self.st["trail"][-260:]

    def mark_visited(self, center):
        with self._lock:
            self.st["visited"].append((float(center[0]), float(center[1])))

    def new_round(self, n):
        with self._lock:
            self.st["round"] = n
            self.st["visited"] = []
            self.st["trail"] = []
            self.st["spot"] = None
            self.st["err"] = None

    def snapshot(self):
        with self._lock:
            s = dict(self.st)
            s["shapes"] = list(self.st["shapes"])
            s["visited"] = list(self.st["visited"])
            s["trail"] = list(self.st["trail"])
            s["spot"] = tuple(self.st["spot"]) if self.st["spot"] else None
            s["quad"] = None if self.st["quad"] is None else np.array(self.st["quad"], float)
        return s

    # ------------------------------------------------------------ 窗口（主线程）
    def start(self):
        """必须在主线程调用：创建 Tk 窗口。"""
        try:
            import tkinter as tk
            self.root = tk.Tk()
            self.root.title(self.title)
            self.root.resizable(False, False)
            self.label = tk.Label(self.root, bg="black")
            self.label.pack()
            tk.Label(self.root,
                     text="绿色=A4纸面  黄色=当前目标  蓝色=已定位轨迹  红色=激光轨迹  |  关闭窗口不影响流程",
                     font=("Microsoft YaHei", 9)).pack()
            self.root.protocol("WM_DELETE_WINDOW", self._on_close)
            self.root.update()
        except Exception as e:
            self.ok = False
            self.root = None
            print(f"[实时窗口] 创建失败（{e}），流程继续")

    def _on_close(self):
        self.closed = True
        try:
            self.root.destroy()
        except Exception:
            pass
        self.root = None

    def pump(self):
        """主线程里刷新一帧；主流程在运动/测量/停留期间都会调用。"""
        if self.root is None or self.closed:
            return
        f = self.cam.latest()
        if f is not None:
            vis = self.render(f)
            rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
            photo = ImageTk.PhotoImage(Image.fromarray(rgb).resize((960, 540)))
            self.label.configure(image=photo)
            self.label.image = photo        # 防止被 GC 回收
        try:
            self.root.update_idletasks()
            self.root.update()
        except Exception:
            self.closed = True
            self.root = None

    def stop(self):
        if self.root is not None:
            try:
                self.root.destroy()
            except Exception:
                pass
            self.root = None

    # ------------------------------------------------------------ 绘制
    @staticmethod
    def _label(vis, text, x, y, scale=0.62, color=(0, 255, 255), thick=2):
        cv2.putText(vis, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                    (0, 0, 0), thick + 3, cv2.LINE_AA)
        cv2.putText(vis, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                    color, thick, cv2.LINE_AA)

    def render(self, frame):
        s = self.snapshot()
        vis = frame.copy()
        h, w = vis.shape[:2]

        # A4 纸面
        if s["quad"] is not None:
            q = np.round(s["quad"]).astype(np.int32)
            cv2.polylines(vis, [q], True, (0, 200, 0), 2, cv2.LINE_AA)

        # 已访问目标的连线（定位轨迹）
        visited = s["visited"]
        if len(visited) >= 2:
            pts = np.round(np.array(visited)).astype(np.int32)
            cv2.polylines(vis, [pts], False, (0, 210, 255), 2, cv2.LINE_AA)
        for k, (x, y) in enumerate(visited, 1):
            cv2.circle(vis, (int(x), int(y)), 5, (0, 210, 255), -1)
            cv2.putText(vis, str(k), (int(x) + 7, int(y) - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 210, 255), 1, cv2.LINE_AA)

        # 8 个图形中心与编号
        cur = s["current"]
        for i, sh in enumerate(s["shapes"], 1):
            x, y = int(sh["center"][0]), int(sh["center"][1])
            if i == cur:
                col = (0, 255, 255)
                cv2.circle(vis, (x, y), 24, col, 2, cv2.LINE_AA)
                cv2.drawMarker(vis, (x, y), col, cv2.MARKER_CROSS, 26, 2)
            elif i <= len(visited):
                col = (0, 190, 0)
                cv2.drawMarker(vis, (x, y), col, cv2.MARKER_TILTED_CROSS, 18, 2)
            else:
                col = (150, 160, 160)
                cv2.drawMarker(vis, (x, y), col, cv2.MARKER_CROSS, 18, 1)
            cv2.putText(vis, str(i), (x + 10, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)

        # 光斑移动轨迹（最近 260 点）
        trail = s["trail"]
        if len(trail) >= 2:
            tp = np.round(np.array(trail)).astype(np.int32)
            cv2.polylines(vis, [tp], False, (60, 60, 255), 1, cv2.LINE_AA)

        # 当前光斑
        if s["spot"] is not None:
            x, y = int(s["spot"][0]), int(s["spot"][1])
            cv2.circle(vis, (x, y), 14, (0, 0, 255), 2, cv2.LINE_AA)
            cv2.drawMarker(vis, (x, y), (0, 0, 255), cv2.MARKER_CROSS, 10, 1)

        # 顶部信息条
        cv2.rectangle(vis, (0, 0), (w, 62), (20, 20, 20), -1)
        self._label(vis, f"ROUND {s['round']}  |  TARGET {cur}/{len(s['shapes'])}", 14, 26,
                    0.66, (255, 255, 255))
        err = s["err"]
        tail = f"ERR {err:.1f}px" if err is not None else "ACQUIRING"
        self._label(vis, tail, w - 220, 26, 0.66,
                    (0, 255, 0) if err is not None and err <= 20 else (0, 200, 255))
        self._label(vis, s["msg"], 14, 52, 0.52, (200, 200, 200), 1)
        self._label(vis, "green=paper  yellow=current  blue=route  red=laser trail",
                    w - 470, 52, 0.44, (170, 170, 170), 1)
        return vis
