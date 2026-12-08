# -*- coding: utf-8 -*-
"""系统参数。所有可调量集中在此，便于复现实验。"""

# ---------------- 硬件 ----------------
PORT = "COM7"
BAUD = 115200
AXIS_SWAP = True          # 物理接线 PA0=俯仰 / PA1=偏航，Y/P 字段需交换
ANGLE_LIMIT = 50.0        # 固件限幅 ±50°
CAM_PREFER = "general"
WIDTH, HEIGHT = 1280, 720
FPS = 30

# ---------------- 运动 ----------------
VMAX = 30.0               # 峰值角速度 度/s（任务书指标）
AMAX = 180.0              # 峰值角加速度 度/s^2
SEND_HZ = 40
DEADBAND_DEG = 0.30       # 名义死区（实测静摩擦等效约 1deg）
BACKLASH_DEG = 2.0        # 单向逼近预压量：实测回程空程约 1deg/22px，需 2deg 越过
APPROACH_HOLD = 0.10      # 预压后等待（秒）
SETTLE_WAIT = 0.28        # 指向下发后的机械响应下限（实测压到 0.22 会让到位不稳）

# ---------------- 视觉 ----------------
# 背景建模：取 N 帧逐像素最小值，激光在至少一帧里离开该位置
BG_POSES = 3
BG_SETTLE = 0.38          # 底图姿态到位后的停稳等待（实测压到 0.25 会读到拖影，光斑丢失）
LASER_DIFF_THR = 26       # 背景减法阈值
CORE_MIN_AREA = 6         # 过曝白核最小面积
CORE_V = 245
LASER_GATE = 260.0        # 预测门限（像素），仅用于剔除远处的噪声块
SHAPE_SAT_MIN = 55
SHAPE_VAL_MIN = 55
SHAPE_AREA_MIN = 140
SHAPE_AREA_MAX = 2600
SHAPE_MARGIN = 26         # 距纸边最小距离
EXPECT_SHAPES = 8
PAPER_AREA_FRAC = 0.12    # A4 至少占画面 12%
PAPER_ASPECT = 297.0 / 210.0
PAPER_RATIO_MIN = 1.25    # 透视下 A4 长宽比允许范围（实测 1.40）
PAPER_RATIO_MAX = 1.58

# ---------------- 标定 ----------------
CALIB_FILE = "calib_model.json"
GRID_N = 7                # 7x7 = 49 个采样点
# 范围由实机探测确定：yaw 约 2~34、pitch 约 -30~-12 时光斑稳定落在纸内且未到限位
SPAN_YAW = 16.0
SPAN_PITCH = 9.0
CALIB_SETTLE = 0.34
CALIB_SAT_PX = 4.0        # 角度变化 >=3deg 而光斑位移 <4px 视为饱和/限位
MIN_SAMPLES = 20

# 局部加权仿射映射
LWR_K = 14                # 近邻个数
LWR_BANDWIDTH = 9.0       # 高斯核带宽（度）
LWR_REG = 1e-3            # 岭正则，防病态

# ---------------- 瞄准 ----------------
AIM_TOL = 20.0            # 达标判定阈值
AIM_REFINE = 10.0         # 锁定中心统计阈值（≤10px 计为真正压到中心），不触发修正
AIM_STEP_SMALL = 0.8      # 小误差时的修正步长上限（度），防止一次修正过冲
AIM_JUMP_PX = 40.0        # 修正阶段单次位移上限；超过判为光斑误检（正常一步 ≤16px）
AIM_MAX_CORR = 2          # 最多两次修正：模拟舵机死区下反复小修正只会越修越差
AIM_STEP_MAX = 6.0        # 单次修正最大角度
AIM_MIN_STEP = 0.10       # 小于此值不再下发（避免死区空转）
AIM_STALL_PX = 1.0        # 连续两次光斑位移 <1px 判定进入死区
AIM_DAMP = 40.0           # 阻尼最小二乘正则（抑制雅可比病态时的过冲）
HOLD_SECONDS = 0.5        # 到位后停留（任务书 3s 模式用 --hold 3 恢复）
HOME_DEFAULT = (18.0, -21.0)

# ---------------- 输出 ----------------
DATA_DIR = "验收数据"
