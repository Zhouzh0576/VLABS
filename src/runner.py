#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""激光指向系统主流程（重写版）

    python runner.py --recalib            # 首次：建底图 + 标定 + 完整验收
    python runner.py                      # 复用标定，完整验收
    python runner.py --calib-only --recalib
    python runner.py --window --save      # 实时窗口 + 每个目标截图
    python runner.py --dry                # 不接串口（仅调试流程）

流程：锁 A4 -> 建无激光底图 -> 识别 8 图形 -> 标定/复用映射
      -> 逐目标逆映射解角度 -> S 曲线走位 -> 死区感知闭环修正 -> 停留 3s
      -> 记录误差/耗时并保存截图与 JSON
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import config as C
import io_u
import mapping
import vision
from capture import Camera
from live_view import LiveView
from motion import Gimbal


# ================================================================ 标定
def calibrate(cam, gim, bg, quad, home, grid=C.GRID_N,
              span_y=C.SPAN_YAW, span_p=C.SPAN_PITCH, save=True):
    print(f"\n[标定] {grid}x{grid} 网格  Yaw {home[0]:+.0f}±{span_y:.0f}  "
          f"Pitch {home[1]:+.0f}±{span_p:.0f}")
    ys = np.linspace(home[0] - span_y, home[0] + span_y, grid)
    ps = np.linspace(home[1] - span_p, home[1] + span_p, grid)
    path = []
    for j, p in enumerate(ps):                 # 蛇形路径，减少总行程
        row = ys if j % 2 == 0 else ys[::-1]
        path.extend((float(y), float(p)) for y in row)

    q = np.round(quad).astype(np.int32)
    gim.jump(home[0], home[1], settle=0.5)
    f = cam.median(n=3)
    hint = vision.laser_center(f, bg) if f is not None else None
    print(f"[标定] 起始光斑 {hint}")

    samples, rejected = [], 0
    t0 = time.time()
    last_ang = None
    for k, (y, p) in enumerate(path, 1):
        # 与瞄准时采用同一套「单向逼近」到达方式，保证标定样本和实测指向
        # 处在相同机械状态（否则齿隙/静摩擦会造成 20~30px 的系统性首解偏差）
        gim.approach(y, p)
        time.sleep(C.CALIB_SETTLE)
        f = cam.median(n=3, drop=2)
        if f is None:
            rejected += 1
            continue
        # 背景减法后全场只剩激光一个候选，无需旧方案那套「预测门限 + 状态机」
        pt = vision.laser_center(f, bg, hint=None)
        if pt is None:
            rejected += 1
            continue
        # 只保留真正落在纸面上的样本
        if cv2.pointPolygonTest(q, (float(pt[0]), float(pt[1])), True) < -8:
            print(f"   [{k:2d}/{len(path)}] Y{y:+.0f} P{p:+.0f} 出纸面，丢弃")
            rejected += 1
            continue
        # 位移上限随角度步长自适应（蛇形换行时角度跳变大，固定门限会误杀整行首点）
        if hint is not None and last_ang is not None:
            dang = math.hypot(y - last_ang[0], p - last_ang[1])
            dpx = math.hypot(pt[0] - hint[0], pt[1] - hint[1])
            limit = max(260.0, 32.0 * dang)
            if dpx > limit:
                print(f"   [{k:2d}/{len(path)}] Y{y:+.0f} P{p:+.0f} 位移异常，丢弃")
                rejected += 1
                continue
            # 到纸边/机械限位时角度再变光斑也不动，这类「饱和点」会严重污染局部回归
            if dang >= 3.0 and dpx < C.CALIB_SAT_PX:
                print(f"   [{k:2d}/{len(path)}] Y{y:+.0f} P{p:+.0f} 饱和(位移{dpx:.1f}px)，丢弃")
                rejected += 1
                continue
        samples.append((y, p, pt[0], pt[1]))
        hint = pt
        last_ang = (y, p)
        if k % 7 == 0 or k == len(path):
            print(f"   [{k:2d}/{len(path)}] 有效 {len(samples)}  最近 Y{y:+.0f} P{p:+.0f}"
                  f" -> ({pt[0]:.0f},{pt[1]:.0f})")

    gim.jump(home[0], home[1], settle=0.15)   # 标定结束全速回中心
    print(f"[标定] 采样完成 {len(samples)}/{len(path)} 有效，{rejected} 丢弃，"
          f"耗时 {time.time()-t0:.1f}s")
    if len(samples) < C.MIN_SAMPLES:
        raise RuntimeError("有效标定点太少，检查激光是否常亮、纸面是否完整")

    model = mapping.LocalMap(samples)
    met = model.residuals()
    print(f"[标定] 局部映射 角度步长 {model.step_deg:.1f}deg / "
          f"像素步长 {model.step_px:.1f}px")
    print(f"[标定] 留一交叉验证残差 RMS {met['rms']:.2f}px  "
          f"中位 {met['median']:.2f}px  最大 {met['max']:.2f}px")
    if save:
        path_out = os.path.join(os.path.dirname(os.path.abspath(__file__)), C.CALIB_FILE)
        model.save(path_out, quad, home)
        io_u.imwrite(io_u.data_path("_calib_samples.png"),
                     draw_calib(bg, quad, samples))
        print(f"[标定] 模型已保存 {path_out}")
    return model


def draw_calib(bg, quad, samples):
    vis = bg.copy()
    cv2.polylines(vis, [np.round(quad).astype(np.int32)], True, (0, 210, 0), 2)
    for (y, p, x, yy) in samples:
        cv2.circle(vis, (int(x), int(yy)), 4, (0, 0, 255), -1)
        cv2.putText(vis, f"{y:.0f}/{p:.0f}", (int(x) + 5, int(yy) - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (180, 180, 255), 1, cv2.LINE_AA)
    return vis


# ================================================================ 测量
def measure(cam, bg, hint=None, stable=True, max_time=0.60, tol=1.8, quad=None,
            gate=None):
    """定位光斑：多帧中值 + 停稳判据 + 纸面约束。

    固定 sleep 在不同行程下不可靠（行程大时舵机还没到位，读到的是途中位置），
    所以改为轮询到「相邻两次读数差 <1.2px」才采信。这也是本系统取代旧版
    wait_until_still 状态机的做法：只判停稳，不做预测门限。
    """
    pts, prev = [], None
    t0 = time.time()
    while time.time() - t0 < max_time:
        f = cam.read()
        if f is None:
            continue
        p = vision.laser_center(f, bg, hint=hint,
                                gate=C.LASER_GATE if gate is None else gate)
        if p is None:
            continue
        # 纸外的白桌面/胶带反光也会形成「白核」，一律排除
        if quad is not None and cv2.pointPolygonTest(
                np.round(quad).astype(np.int32), (float(p[0]), float(p[1])), True) < -15:
            continue
        if LIVE is not None:
            LIVE.add_spot(p)
            LIVE.pump()
        pts.append(p)
        if not stable:
            break
        if prev is not None and math.hypot(p[0] - prev[0], p[1] - prev[1]) < tol \
                and len(pts) >= 3:
            break
        prev = p
    if not pts:
        return None
    a = np.array(pts[-4:])
    return float(np.median(a[:, 0])), float(np.median(a[:, 1]))


# ================================================================ 瞄准
def aim_target(cam, gim, bg, model, target, tol, quad, idx, total, home=None,
               window=False, save=False, hold=C.HOLD_SECONDS, refine=None):
    """tol = 任务书达标判定(20px)；refine = 实际收敛目标，压到图形中心(默认 6px)。"""
    refine = C.AIM_REFINE if refine is None else min(float(refine), float(tol))
    tx, ty = target["center"]
    t_start = time.time()
    (yaw, pitch), d0 = model.inverse(tx, ty)
    initial_angle = [round(yaw, 2), round(pitch, 2)]
    print(f"  逆映射 Y{yaw:+.2f} P{pitch:+.2f}  外推距离 {d0:.0f}px  "
          f"达标即停 {tol:.0f}px / 锁定中心统计 {refine:.0f}px")
    if LIVE is not None:
        LIVE.set(current=idx, err=None, msg=f"Aiming target {idx}/{total} ...")

    gim.approach(yaw, pitch)
    t_move = time.time() - t_start
    time.sleep(C.SETTLE_WAIT)
    spot = measure(cam, bg, hint=None, quad=quad)
    # 首测离目标过远（>60px）基本是偶发的机械未到位/齿隙卡滞，而非模型误差：
    # 回工作中心重新走位一次，让舵机重新越过空程。
    if home is not None and (spot is None or
                             math.hypot(spot[0] - tx, spot[1] - ty) > 60.0):
        print("  首测异常，回工作中心重走位")
        gim.approach(home[0], home[1])
        time.sleep(0.15)
        gim.approach(yaw, pitch)
        time.sleep(C.SETTLE_WAIT)
        spot = measure(cam, bg, hint=None, quad=quad)
        if spot is not None:
            print(f"  重走位后光斑 ({spot[0]:.0f},{spot[1]:.0f})")
    history = []
    prev_spot = None
    prev_err = None
    stall = 0

    for k in range(C.AIM_MAX_CORR + 1):
        stop_now = False
        if spot is None:
            print("  光斑丢失，重测")
            time.sleep(0.20)
            spot = measure(cam, bg, hint=None, quad=quad)
            if spot is None:
                break
        # 根本性防跳：修正一步最多零点几度，真实位移不会超过 AIM_JUMP_PX。
        # 超过一律判为误检，严格以上一可信位置为门限重测；仍找不到就沿用
        # 上一可信位置并结束，绝不把假光斑写进收敛历史。这样既不会出现
        # 「莫名跳变」，也不会触发后面的回退动作（锁定后不再乱动）。
        if prev_spot is not None and math.hypot(
                spot[0] - prev_spot[0], spot[1] - prev_spot[1]) > C.AIM_JUMP_PX:
            print("  检测到光斑跳变（误检），按上一可信位置重测")
            alt = measure(cam, bg, hint=prev_spot, quad=quad, gate=C.AIM_JUMP_PX)
            if alt is None:
                spot = prev_spot
                stop_now = True
            else:
                spot = alt

        ex, ey = tx - spot[0], ty - spot[1]
        err = math.hypot(ex, ey)
        print(f"  修正{k}: 光斑({spot[0]:7.1f},{spot[1]:7.1f}) "
              f"误差({ex:+6.1f},{ey:+6.1f}) |e|={err:5.1f}px")
        # 实测无收益判断：上一次修正若没让误差降低 ≥1px，说明已卡在舵机
        # 死区里，再下发只会让云台白动一下（视觉上「定到中心又动一次」）。
        no_gain = (k >= 1 and prev_err is not None and err >= prev_err - 1.0)
        history.append({"k": k, "spot": [round(spot[0], 2), round(spot[1], 2)],
                        "err": round(err, 2), "angle": [round(yaw, 2), round(pitch, 2)]})
        prev_err = err
        # 达标即停：首解 ≤20px 就锁定，绝不再为 10px 阈值做第二次定位。
        # 实测这台 1° 死区舵机上，10~15px 的闭环小修正大多让误差变大
        # （nogain 轮 3 个目标修完反而更差），且视觉上就是「重复定位」。
        # 只有未达标（>20px）时才允许有限次修正兜底；refine 仅用于统计
        # 真正压进 10px 的「锁定中心」个数。
        if err <= tol or k == C.AIM_MAX_CORR or stop_now:
            break
        if no_gain:
            print(f"  上一次修正无收益（{err:.1f}px 附近），停止并保持当前位置")
            break

        # 舵机死区 0.3deg ≈ 5~6px：连续两次光斑不响应说明指令被死区吃掉
        if prev_spot is not None and math.hypot(
                spot[0] - prev_spot[0], spot[1] - prev_spot[1]) < C.AIM_STALL_PX:
            stall += 1
            if stall >= 2:
                print("  进入舵机死区（光斑不再响应），锁定在当前最好位置")
                break
        else:
            stall = 0

        # 每次都在「当前工作点」重取局部模型的雅可比。
        # 注：曾尝试用实测位移做 Broyden 在线更新，但在带齿隙/死区的模拟舵机上
        # 会把导数带偏（实测 0/8），故固定使用标定模型的局部导数 + 实测反馈迭代。
        _, _, J, _ = model.forward(yaw, pitch)
        e = np.array([ex, ey], float)
        try:
            d = np.linalg.solve(J.T @ J + C.AIM_DAMP * np.eye(2), J.T @ e)
        except np.linalg.LinAlgError:
            break
        # 小误差时限幅：一次修正的位移必须小于误差本身，否则会越过目标再回拉，
        # 表现为「已经对准又跑偏」。大误差时才放开到 6°。
        step_cap = C.AIM_STEP_SMALL if err < 25.0 else C.AIM_STEP_MAX
        d = np.clip(d, -step_cap, step_cap)
        if float(np.max(np.abs(d))) < C.AIM_MIN_STEP:
            print("  修正量小于舵机死区，停止下发（避免空转抖动）")
            break
        ny = float(np.clip(yaw + d[0], -C.ANGLE_LIMIT, C.ANGLE_LIMIT))
        np_ = float(np.clip(pitch + d[1], -C.ANGLE_LIMIT, C.ANGLE_LIMIT))
        prev_spot = np.asarray(spot, float).copy()
        history[-1]["delta_deg"] = [round(float(d[0]), 3), round(float(d[1]), 3)]
        gim.approach(ny, np_)       # 每次都单向逼近，消除回程空程
        yaw, pitch = ny, np_
        time.sleep(C.SETTLE_WAIT)
        spot = measure(cam, bg, hint=spot, quad=quad)

    final_err = history[-1]["err"] if history else None
    # 不做任何「回退到最佳观测」的云台移动：那会在已经对准之后再动一次，
    # 视觉上就是用户反馈的「锁定上去又跑偏 / 红色正方形锁两次」。
    # 改为靠「最多两次修正 + 40px 跳变拦截 + 小步长限幅」保证不越修越差。
    t_correct = time.time() - t_start - t_move

    # 可视化
    if window or save:
        f = cam.read()
        if f is None:
            f = bg.copy()
        vis = vision.overlay(f, quad, ctx_shapes, spot=spot, current=idx,
                             info=f"LWR local map | corrections {len(history)-1}",
                             err=final_err)
        if save:
            io_u.imwrite(io_u.data_path(f"aim_{idx:02d}.png"), vis)

    # 停留期间实时窗口继续刷新：把本次目标标为已访问并画出到中心的连线
    if LIVE is not None:
        LIVE.mark_visited((tx, ty))
        LIVE.set(err=final_err, msg=f"Target {idx} locked, holding {hold:.1f}s")
        end = time.time() + hold       # 停留期间窗口继续实时刷新
        while time.time() < end:
            LIVE.pump()
            time.sleep(0.033)
    else:
        time.sleep(hold)
    total_t = time.time() - t_start
    return {"i": idx, "target": [round(tx, 2), round(ty, 2)],
            "initial_angle": initial_angle,
            "final_angle": [round(yaw, 2), round(pitch, 2)],
            "final_spot": None if spot is None else [round(spot[0], 2), round(spot[1], 2)],
            "extrapolation_px": round(d0, 1),
            "history": history, "final_err": final_err,
            "n_corrections": max(0, len(history) - 1),
            "time_move": round(t_move, 2), "time_correct": round(t_correct, 2),
            "time_hold": hold, "time_total": round(total_t, 2),
            "tol": tol, "refine": refine,
            "ok": bool(final_err is not None and final_err <= tol),
            "locked": bool(final_err is not None and final_err <= refine)}


# 供可视化读取的全局（避免每个函数都传 shapes）
ctx_shapes = []
LIVE = None               # 实时窗口实例，仅 --window 时创建


# ================================================================ 主流程
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--recalib", action="store_true")
    ap.add_argument("--calib-only", action="store_true")
    ap.add_argument("--home", nargs=2, type=float, default=list(C.HOME_DEFAULT),
                    metavar=("YAW", "PITCH"))
    ap.add_argument("--span-y", type=float, default=C.SPAN_YAW)
    ap.add_argument("--span-p", type=float, default=C.SPAN_PITCH)
    ap.add_argument("--hold", type=float, default=C.HOLD_SECONDS)
    ap.add_argument("--tol", type=float, default=C.AIM_TOL)
    ap.add_argument("--refine", type=float, default=C.AIM_REFINE,
                    help="实际收敛目标(px)，压到图形中心；默认 6")
    ap.add_argument("--online", action="store_true",
                    help="把每个目标的停稳实测点并入映射模型")
    ap.add_argument("--window", action="store_true")
    ap.add_argument("--save", action="store_true", default=True)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--tag", default="run")
    args = ap.parse_args()
    home = tuple(args.home)

    t0 = time.time()
    global ctx_shapes, LIVE
    gim = Gimbal(dry=args.dry)
    cam = Camera()
    if args.window:
        cam.start_stream()          # 统一帧源，窗口与主流程不争抢摄像头
        LIVE = LiveView(cam)
        LIVE.set(msg="Building laser-free background ...")
        LIVE.start()                # 主线程创建 Tk 窗口
        gim.on_tick = LIVE.pump if LIVE.ok else None   # 串口运动期间也刷新画面
        print("[实时窗口] 已启动：画面 + 定位轨迹（关闭窗口不影响流程）")

    # 1) 底图（顺带消除激光，得到干净靶纸）
    # 起点 = 标定网格中心 = 归位点，三者都是 home。
    # 底图只需让激光错开到几个不同位置；幅度缩小后用 S 曲线平滑走位，
    # 不再有单步直跳造成的「启动抖两下」。
    bg_poses = [home, (home[0] + 8, home[1] + 6), (home[0] - 8, home[1] - 6)]
    print("\n[1/5] 建立无激光静态底图")
    bg, _ = vision.build_background(
        cam, gim, bg_poses,
        on_tick=(LIVE.pump if (LIVE is not None and LIVE.ok) else None))
    io_u.imwrite(io_u.data_path("_background.png"), bg)

    # 2) 锁 A4 + 识别图形
    print("\n[2/5] 锁定 A4 与识别图形")
    quad = vision.find_paper(bg)
    if quad is None:
        raise RuntimeError("A4 锁定失败")
    w = 0.5 * (np.linalg.norm(quad[1] - quad[0]) + np.linalg.norm(quad[2] - quad[3]))
    h = 0.5 * (np.linalg.norm(quad[3] - quad[0]) + np.linalg.norm(quad[2] - quad[1]))
    px_per_mm = w / 297.0
    print(f"[纸面] 四角 {np.round(quad, 1).tolist()}")
    print(f"[纸面] {w:.0f}x{h:.0f}px  比例 {max(w,h)/min(w,h):.3f}  "
          f"1px≈{1/px_per_mm:.3f}mm")
    shapes, _ = vision.find_shapes(bg, quad)
    ctx_shapes = shapes
    if LIVE is not None:
        LIVE.set(quad=quad, shapes=shapes, msg="8 targets detected - starting")
    print(f"[图形] 检出 {len(shapes)} 个: "
          f"{[(round(s['center'][0]), round(s['center'][1])) for s in shapes]}")
    if len(shapes) != C.EXPECT_SHAPES:
        print(f"[警告] 期望 {C.EXPECT_SHAPES} 个图形，实际 {len(shapes)} 个")

    io_u.imwrite(io_u.data_path("_detect.png"),
                 vision.overlay(bg, quad, shapes, info="detected shapes (laser removed)"))

    # 3) 映射模型
    print("\n[3/5] 角度-像素映射")
    calib_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), C.CALIB_FILE)
    model = None if args.recalib else mapping.LocalMap.load(calib_path, quad)
    if model is None:
        model = calibrate(cam, gim, bg, quad, home,
                          span_y=args.span_y, span_p=args.span_p)
    if args.calib_only:
        cam.release()
        gim.close()
        return 0

    # 4) 逐目标瞄准
    print(f"\n[4/5] 逐目标瞄准（达标即停 {args.tol:.0f}px / 锁定中心统计 {args.refine:.0f}px，"
          f"停留 {args.hold:.1f}s）")
    results = []
    for i, s in enumerate(shapes, 1):
        print(f"\n=== 目标 {i}/{len(shapes)} ({s['center'][0]:.0f},{s['center'][1]:.0f}) ===")
        r = aim_target(cam, gim, bg, model, s, args.tol, quad, i, len(shapes),
                       home=home, window=args.window, save=args.save,
                       hold=args.hold, refine=args.refine)
        results.append(r)
        print(f"   -> {'OK' if r['ok'] else 'NG'} / "
              f"{'LOCKED' if r['locked'] else 'near'}  {r['final_err']} px, "
              f"{r['time_total']:.2f}s, 修正 {r['n_corrections']} 次")
        # 在线标定：把停稳后的真实读数并入映射，后续目标首解更准
        if args.online and r["final_spot"] is not None \
                and r["final_err"] is not None and r["final_err"] < 40:
            model.add_observation(r["final_angle"][0], r["final_angle"][1],
                                  r["final_spot"][0], r["final_spot"][1])

    gim.move_to(home[0], home[1], speed_scale=3.0)   # 归位：同一条 S 曲线，时间轴压缩 3×
    ack = gim.sync()
    if LIVE is not None:
        LIVE.set(msg="DONE - press STM32 RESET to run again", current=0)
        LIVE.stop()
        LIVE = None
    cam.release()
    gim.close()

    # 5) 汇总
    ok = sum(1 for r in results if r["ok"])
    locked = sum(1 for r in results if r["locked"])
    errs = [r["final_err"] for r in results if r["final_err"] is not None]
    total_t = time.time() - t0
    summary = {
        "success": ok, "total": len(results),
        "locked_center": locked,
        "success_rate": round(ok / max(1, len(results)), 3),
        "locked_rate": round(locked / max(1, len(results)), 3),
        "err_mean_px": round(float(np.mean(errs)), 2) if errs else None,
        "err_max_px": round(float(np.max(errs)), 2) if errs else None,
        "err_mean_mm": round(float(np.mean(errs)) / px_per_mm, 2) if errs else None,
        "target_time_mean_s": round(float(np.mean([r["time_total"] for r in results])), 2),
        "total_time_s": round(total_t, 2),
        "corrections_mean": round(float(np.mean([r["n_corrections"] for r in results])), 2),
        "serial_sent": gim.sent, "serial_ack": ack,
    }
    report = {
        "stamp": time.strftime("%Y-%m-%d %H:%M:%S"), "tag": args.tag,
        "home": list(home), "paper_quad": np.round(quad, 1).tolist(),
        "paper_width_px": round(w, 1), "px_per_mm": round(1 / px_per_mm, 4),
        "shapes": [{"i": i, "center": [round(s["center"][0], 1),
                                        round(s["center"][1], 1)],
                    "area": round(s["area"], 1)} for i, s in enumerate(shapes, 1)],
        "model": {"method": "locally-weighted-quadratic", "n_samples": len(model.A),
                  "step_deg": round(model.step_deg, 2), "step_px": round(model.step_px, 2),
                  "loocv_final": model.residuals()},
        "aim_tol_px": args.tol, "aim_refine_px": args.refine, "hold_s": args.hold,
        "targets": results, "summary": summary,
    }
    out = io_u.data_path(f"验收_{args.tag}_{time.strftime('%H%M%S')}.json")
    io_u.save_json(out, report)

    print("\n" + "=" * 58)
    print(f"汇总: 达标 {ok}/{len(results)}  锁定中心 {locked}/{len(results)}  "
          f"平均误差 {summary['err_mean_px']} px ({summary['err_mean_mm']} mm)  "
          f"最大 {summary['err_max_px']} px")
    print(f"      单目标平均 {summary['target_time_mean_s']} s  "
          f"全流程 {summary['total_time_s']} s  平均修正 {summary['corrections_mean']} 次")
    print(f"      串口下发 {gim.sent} 条，末条回显 {ack}")
    print(f"      数据 {out}")
    print("=" * 58)
    return 0 if ok == len(results) else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as e:
        import traceback
        traceback.print_exc()
        print(f"\n运行失败: {e}")
        sys.exit(9)
