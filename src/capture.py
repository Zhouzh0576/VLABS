# -*- coding: utf-8 -*-
"""相机采集。按设备名挑选，固定 1280x720 / MJPG，提供多帧中值降噪。

可选「采集线程」模式：开启后由后台线程持续读帧并缓存最新一帧，
所有 read/median 都从缓存取，这样实时窗口与主流程不会争抢同一个
VideoCapture 句柄（直接多线程 cap.read 会互相丢帧）。
"""
import threading
import time

import cv2
import numpy as np

import config as C


def device_names():
    try:
        from pygrabber.dshow_graph import FilterGraph
        return FilterGraph().get_input_devices()
    except Exception:
        return []


class Camera:
    def __init__(self, index=None, width=C.WIDTH, height=C.HEIGHT, warmup=30):
        self.cap = None
        self.name = ""
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._pump_thread = None
        names = device_names()
        cands = ([i for i, n in enumerate(names) if C.CAM_PREFER.lower() in n.lower()]
                 + [i for i in range(len(names))])
        if index is not None:
            cands = [index]
        if not cands:
            cands = list(range(4))
        print(f"[相机] 设备: {names}")

        for idx in cands:
            cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
            if not cap.isOpened():
                cap.release()
                continue
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            # DSHOW 约定：0.75 = 自动曝光开，0.25 = 手动（会把曝光值压到极小→全黑）。
            # 该设置会写进 UVC 设备并跨进程残留，必须显式设回自动，不能省略。
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)
            frame = None
            for _ in range(warmup):
                ok, f = cap.read()
                if ok and f is not None and f.mean() > 1:
                    frame = f
            if frame is None:
                cap.release()
                continue
            self.cap = cap
            self.name = names[idx] if idx < len(names) else str(idx)
            print(f"[相机] 使用 [{idx}] {self.name}  {frame.shape[1]}x{frame.shape[0]}")
            return
        raise RuntimeError("没有可用的摄像头（确认未被其他程序占用）")

    # ------------------------------------------------------------ 采集线程
    def _pump(self):
        while not self._stop.is_set():
            if self.cap is None:
                break
            ok, f = self.cap.read()
            if ok and f is not None:
                with self._lock:
                    self._frame = f
                    self._seq += 1
            else:
                time.sleep(0.002)

    def start_stream(self):
        """开启持续采集；此后 read()/median() 都从最新帧缓存取。"""
        if self._pump_thread is not None:
            return
        self._stop.clear()
        self._pump_thread = threading.Thread(target=self._pump, daemon=True)
        self._pump_thread.start()
        time.sleep(0.20)

    def latest(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def read(self):
        if self._pump_thread is not None:
            # 必须等到「新的一帧」再返回：否则停稳判据会拿同一帧比较，
            # 误判为已经静止（实测带窗口时指向误差因此从 9.2px 升到 11px）。
            start = self._seq
            t0 = time.time()
            while self._seq == start and time.time() - t0 < 0.045:
                time.sleep(0.002)
            return self.latest()
        ok, f = self.cap.read()
        return f if ok and f is not None else None

    def flush(self, n=4):
        """丢掉传感器/驱动缓存里的旧帧。下发角度后必须先 flush。"""
        if self._pump_thread is not None:
            time.sleep(n / 30.0)
            return self.latest()
        last = None
        for _ in range(n):
            ok, f = self.cap.read()
            if ok:
                last = f
        return last

    def median(self, n=5, drop=2):
        """停稳后取 n 帧逐像素中值，抑制散粒噪声与自动曝光抖动。"""
        streaming = self._pump_thread is not None
        if streaming:
            time.sleep(drop / 30.0)      # 让采集线程刷新掉旧帧
        else:
            for _ in range(drop):
                self.cap.read()
        fs = []
        for _ in range(n):
            f = self.read()          # stream 模式下 read() 已保证是新帧
            if f is not None:
                fs.append(f)
        if not fs:
            return None
        return np.median(np.stack(fs), axis=0).astype(np.uint8)

    def release(self):
        if self._pump_thread is not None:
            self._stop.set()
            self._pump_thread.join(timeout=1.0)
            self._pump_thread = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class FileCamera:
    """离线调试：把一组静态图片当作帧源。"""

    def __init__(self, frames):
        self.frames = list(frames)
        self.i = 0

    def read(self):
        f = self.frames[min(self.i, len(self.frames) - 1)]
        self.i += 1
        return f

    def flush(self, n=4):
        return self.read()

    def median(self, n=5, drop=2):
        return self.read()

    def release(self):
        pass
