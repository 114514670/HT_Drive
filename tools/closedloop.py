# -*- coding: utf-8 -*-
"""离线闭环仿真: 用同一个识别器 + 同一套转向律 跑"虚拟开车", 量化贴线效果

    python tools/closedloop.py

场景:
  A 起点在线内, 沿路行驶            -> 应始终贴线
  B 起点横向偏 25px, 车头与路平行    -> 必须自己纠回来 (不能平行跑)
  C 弯道                             -> 弯中不许跑到路外
  D 对照: 只对齐方向 (平行模式)      -> 横向偏差保持不收敛

输出每个场景的横向偏差 RMS / 最大 / 收敛时间。
"""
import math
import os
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import HT_Drive as H  # noqa: E402

W, Hh = 480, 486
CX, CY, R = 0.3260 * W, 0.2839 * Hh, 0.2099 * Hh
MM = (CX, CY)
GRAY = (85, 87, 85)


def world_road(s=0.0):
    """世界坐标里的一条路: 从左下往右上, 带一个弯"""
    pts = []
    for t in np.linspace(-260, 260, 120):
        x = t
        y = -0.0016 * t * t + 40.0 - s      # 抛物线弯
        pts.append((x + 120, y))
    return np.array(pts, np.float32)


def render(car_xy, head_deg, road, width=15):
    roi = np.full((Hh, W, 3), (70, 150, 70), np.uint8)
    cv2.circle(roi, (int(MM[0]), int(MM[1])), int(R * 0.985), (16, 16, 16), -1,
               cv2.LINE_AA)
    p = road - np.array(car_xy, np.float32) + np.array(MM, np.float32)
    cv2.polylines(roi, [np.array(p, np.int32)], False, GRAY, width, cv2.LINE_AA)
    hd = math.radians(head_deg)
    dx, dy = math.sin(hd), -math.cos(hd)
    px, py = -dy, dx
    tip = (MM[0] + dx * 12, MM[1] + dy * 12)
    b1 = (MM[0] - dx * 10 + px * 8, MM[1] - dy * 10 + py * 8)
    b2 = (MM[0] - dx * 10 - px * 8, MM[1] - dy * 10 - py * 8)
    cv2.fillPoly(roi, [np.array([[tip, b1, b2]], np.int32)], (149, 231, 255))
    cv2.circle(roi, (int(MM[0] - dx * 9), int(MM[1] - dy * 9)), 3, (114, 222, 255), -1)
    return roi


def cross_track(car_xy, road):
    """车到路中心线的垂距 (正=车在路右侧)"""
    best = 0.0
    best_d = 1e9
    for i in range(len(road) - 1):
        a = road[i]
        b = road[i + 1]
        ab = b - a
        t = float(np.clip(np.dot(car_xy - a, ab) / max(1e-6, np.dot(ab, ab)), 0, 1))
        q = a + ab * t
        d = car_xy - q
        dist = float(np.hypot(d[0], d[1]))
        if dist < best_d:
            best_d = dist
            n = np.array([-ab[1], ab[0]], np.float32)
            n /= np.linalg.norm(n)
            best = float(np.dot(d, n))
    return best


def drive(off_px=0.0, off_deg=0.0, seconds=12.0, parallel=False, fps=30.0,
          speed=14.0, turn_rate=42.0):
    road = world_road()
    # 起点: 路的 t=0 处 (即 road[len/2]), 横向偏 off_px
    mid = road[len(road) // 2]
    tan = road[len(road) // 2 + 1] - road[len(road) // 2]
    tang = math.degrees(math.atan2(tan[0], -tan[1]))
    nrm = np.array([-tang_ny(tan), tang_nx(tan)], np.float32)
    car = np.array(mid, np.float32) + nrm * off_px
    head = tang + off_deg

    mm = H.MiniMap()
    ema = None
    cts, t_conv = [], None
    for k in range(int(seconds * fps)):
        roi = render(car, head, road)
        out = mm.update(roi)
        if out["ok"]:
            e = (H.wrap180(out["tangent"] - out["head"]) if parallel else out["err"])
            ema = e if ema is None else ema + 0.5 * H.wrap180(e - ema)
            dead = 7.0 if parallel else 1.8
            duty = 0.0 if abs(ema) <= dead else min(0.9, (abs(ema) - dead) / 24.0 + 0.18)
            steer = (1 if ema > 0 else -1) * min(1.0, duty)
        else:
            ema = None
            steer = 0.0
        dt = 1.0 / fps
        head = H.wrap180(head + steer * turn_rate * dt)
        hr = math.radians(head)
        car = car + np.array([math.sin(hr), -math.cos(hr)], np.float32) * speed * dt
        ct = cross_track(car, road)
        cts.append(ct)
        if t_conv is None and abs(ct) < 4.0 and k > 15:
            t_conv = k / fps
    cts = np.array(cts)
    return {"rms": float(np.sqrt((cts ** 2).mean())), "max": float(np.abs(cts).max()),
            "end": float(cts[-5:].mean()), "conv": t_conv}


def tang_nx(t):
    n = np.linalg.norm(t)
    return t[0] / n


def tang_ny(t):
    n = np.linalg.norm(t)
    return t[1] / n


def show(tag, r, limit_rms, limit_max):
    ok = r["rms"] <= limit_rms and r["max"] <= limit_max
    print("  %-4s %-28s RMS=%5.1fpx 最大=%5.1fpx 末值=%5.1fpx 收敛=%s"
          % ("PASS" if ok else "FAIL", tag, r["rms"], r["max"], r["end"],
             ("%.1fs" % r["conv"]) if r["conv"] else "--"))
    return ok


def main():
    print("=" * 78)
    print("HT_Drive 闭环贴线仿真 (480x486 小地图, 30fps, 纯追踪)")
    print("=" * 78)
    allok = True

    print("\n[A] 在线内起步, 沿路直行 12s")
    allok &= show("A 贴线直行", drive(0, 0), 3.0, 6.0)

    print("\n[B] 横向偏 25px, 车头与路平行 (关键: 必须纠回来)")
    r = drive(off_px=25, off_deg=0)
    allok &= show("B 偏左25px 纠偏", r, 12.0, 30.0)
    check_conv = r["conv"] is not None and r["conv"] < 6.0
    print("  %-4s %-28s %s" % ("PASS" if check_conv else "FAIL", "B 6s 内回到 ±4px",
                               ("%.1fs" % r["conv"]) if r["conv"] else "未收敛"))
    allok &= check_conv

    print("\n[C] 弯道 12s")
    allok &= show("C 弯道贴线", drive(0, 8), 4.5, 9.0)

    print("\n[D] 对照: 平行模式 (只对齐方向, 不纠横向)")
    rd = drive(off_px=25, off_deg=0, parallel=True)
    rs = drive(off_px=25, off_deg=0)
    print("  %-4s %-28s RMS=%5.1fpx 最大=%5.1fpx 末值=%5.1fpx"
          % ("INFO", "D 平行模式", rd["rms"], rd["max"], rd["end"]))
    check_d = abs(rd["end"]) > 15.0 and abs(rs["end"]) < 4.0
    print("  %-4s %-28s 平行 %.1fpx vs 严格 %.1fpx"
          % ("PASS" if check_d else "FAIL", "D 证明严格模式才纠偏",
             rd["end"], rs["end"]))
    allok &= check_d

    print("\n" + "=" * 78)
    print("闭环仿真: %s" % ("全部通过" if allok else "有失败"))
    print("=" * 78)
    return 0 if allok else 1


if __name__ == "__main__":
    sys.exit(main())

