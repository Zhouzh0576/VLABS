# -*- coding: utf-8 -*-
"""云台运动：串口协议、严格限幅的五次 S 曲线、舵机死区与齿隙补偿。

与旧实现的区别：
  1. move_to 始终以「实际最后下发的角度」为起点规划，不再从固定 home 出发；
  2. 五次 smoothstep 的峰值速度/加速度有解析上界，按 VMAX/AMAX 反解总时长，
     保证既平顺又不超时，也不需要事后归一化（旧实现归一化会破坏限幅）；
  3. 记录每一条指令与固件回显，便于验收时统计丢包。
"""
import math
import time

import config as C

try:
    import serial
except ImportError:
    serial = None


class Gimbal:
    def __init__(self, port=C.PORT, baud=C.BAUD, swap=C.AXIS_SWAP, dry=False):
        self.swap = swap
        self.dry = dry
        self.ser = None
        self.angle = (0.0, 0.0)      # 最后一次下发到固件的 (yaw, pitch)
        self.sent = 0
        self.acked = 0
        self.on_tick = None          # 实时窗口刷新回调（由 runner 注入）
        self._tick_n = 0
        if dry or serial is None:
            print("[云台] 模拟模式（不下发串口）")
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=0.02)
        except Exception as e:
            print(f"[云台] 打开 {port} 失败: {e}，转为模拟模式")
            self.dry = True
            return
        time.sleep(0.25)
        self.ser.reset_input_buffer()
        print(f"[云台] {port} @ {baud}，轴交换={'开' if swap else '关'}")

    # ------------------------------------------------------------ 底层
    def _write(self, yaw, pitch):
        yaw = float(max(-C.ANGLE_LIMIT, min(C.ANGLE_LIMIT, yaw)))
        pitch = float(max(-C.ANGLE_LIMIT, min(C.ANGLE_LIMIT, pitch)))
        # 固件 Y 字段驱动 PA0(俯仰)，P 字段驱动 PA1(偏航)
        a, b = (pitch, yaw) if self.swap else (yaw, pitch)
        if self.ser is not None:
            self.ser.write(f"Y{a:.2f} P{b:.2f}\n".encode("ascii"))
            self.sent += 1
        self.angle = (yaw, pitch)
        # 每两条指令刷新一次实时窗口（约 20Hz），开销由 move_to 的绝对时间轴吸收
        self._tick_n += 1
        if self.on_tick is not None and self._tick_n % 2 == 0:
            try:
                self.on_tick()
            except Exception:
                pass
        return yaw, pitch

    def send(self, yaw, pitch):
        return self._write(yaw, pitch)

    def sync(self, timeout=0.25):
        """读回固件回显，确认最后一条指令被接收。"""
        if self.ser is None:
            return None
        buf = b""
        t0 = time.time()
        while time.time() - t0 < timeout:
            d = self.ser.read(256)
            if d:
                buf += d
                if b"\n" in buf:      # 收到一整行回显即可返回，不必等满 timeout
                    break
            else:
                time.sleep(0.005)
        text = buf.decode("ascii", errors="replace").strip().splitlines()
        if text:
            self.acked += 1
            return text[-1]
        return None

    def close(self):
        if self.ser is not None:
            self.ser.close()
            self.ser = None

    # ------------------------------------------------------------ 轨迹
    @staticmethod
    def _duration(distance):
        """五次 smoothstep: 峰值 v=1.875*d/T, 峰值 a=5.7735*d/T^2。"""
        if distance < 1e-6:
            return 0.0
        t_v = 1.875 * distance / C.VMAX
        t_a = math.sqrt(5.7735 * distance / C.AMAX)
        return max(t_v, t_a, 0.08)

    @staticmethod
    def _trajectory(y0, p0, y1, p1, hz=C.SEND_HZ):
        """生成一段五次 smoothstep 位置序列（不含起点），返回 (点列, 采样间隔)。"""
        dt = 1.0 / hz
        dist = math.hypot(y1 - y0, p1 - p0)
        if dist < 0.02:
            return [(y1, p1)], dt
        T = Gimbal._duration(dist)
        n = max(8, int(T * hz))
        dt = T / n
        pts = []
        for i in range(1, n + 1):
            u = i / n
            s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            pts.append((y0 + (y1 - y0) * s, p0 + (p1 - p0) * s))
        return pts, dt

    def move_to(self, yaw, pitch, hz=C.SEND_HZ, speed_scale=1.0):
        """从当前角度 S 曲线走到目标角度；speed_scale>1 用于归位加速。

        点位仍是同一条五次 smoothstep（形状不变、无突跳），只是把时间轴压缩，
        因此「更快」不等于「更冲」，端点速度/加速度仍为 0。
        """
        y0, p0 = self.angle
        y1, p1 = self._clamp(yaw), self._clamp(pitch)
        pts, dt = self._trajectory(y0, p0, y1, p1, hz)
        dt /= max(0.1, float(speed_scale))
        t0 = time.time()
        for i, (yy, pp) in enumerate(pts, 1):
            self.send(yy, pp)
            remain = t0 + i * dt - time.time()
            if remain > 0:
                time.sleep(remain)
        self.send(y1, p1)
        return time.time() - t0

    def jump(self, yaw, pitch, settle=None):
        """单步直达（标定采样用），等机械停稳。"""
        self.send(yaw, pitch)
        time.sleep(C.SETTLE_WAIT if settle is None else settle)

    def approach(self, yaw, pitch, backlash=True):
        """齿隙补偿：先退到目标外侧越过空程，再用 S 曲线从固定方向压回。

        实测这台模拟舵机回程空程约 1deg(22px)，且 <1deg 的修正会被静摩擦吃掉。
        预压 2deg 后每次到达的最后一段运动方向/幅度一致，定位才可重复。

        两段轨迹在**同一条时间轴上连续下发**：五次 smoothstep 在段首段尾的
        速度、加速度均为 0，拼接点没有速度突变；相比两次独立 move_to，
        少了中间那次「停下—重新起步」的缝隙，运动更连贯（丝滑）。
        """
        ty, tp = self._clamp(yaw), self._clamp(pitch)
        if not backlash:
            return self.move_to(ty, tp)
        y0, p0 = self.angle
        oy, op = ty - C.BACKLASH_DEG, tp - C.BACKLASH_DEG
        seg1, _ = self._trajectory(y0, p0, oy, op)
        seg2, _ = self._trajectory(oy, op, ty, tp)
        # 预压与压回都保持完整 S 曲线：实测把预压段隔点加速会让齿隙没退干净，
        # 修正后误差反而从 14.6px 跳到 21.8px。这一段属于「影响精度」，不压缩。
        dt = 1.0 / C.SEND_HZ
        t0 = time.time()
        for i, (yy, pp) in enumerate(seg1 + seg2, 1):
            self.send(yy, pp)
            remain = t0 + i * dt - time.time()
            if remain > 0:
                time.sleep(remain)
        self.send(ty, tp)
        return time.time() - t0

    @staticmethod
    def _clamp(v):
        return max(-C.ANGLE_LIMIT, min(C.ANGLE_LIMIT, float(v)))
