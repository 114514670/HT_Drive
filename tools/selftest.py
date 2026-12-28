# -*- coding: utf-8 -*-
"""离线自检: 用合成的小地图图像验证识别/循迹算法, 不需要开游戏。

    python tools/selftest.py

合成图按实机实测值搭:
  圆盘中心 (0.3260W, 0.2839H) 半径 0.2099H  (1920x1080 -> ROI 480x486 时 156.5,138 / r102)
  背景 RGB(16,16,16)  灰路 RGB(85,87,85)  蓝线 RGB(15,212,255)  箭头 RGB(255,231,149)

全部 PASS 返回码 0, 有 FAIL 返回码 1。改任何识别参数后先跑这个。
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

BLUE_BGR = (255, 212, 15)      # RGB(15,212,255)
YELLOW_BGR = (10, 191, 219)    # RGB(219,191,10)
GRAY_BGR = (85, 87, 85)        # RGB(85,87,85) 实机灰路
ARROW_BGR = (149, 231, 255)    # RGB(255,231,149) 实机箭头主体
TAIL_BGR = (114, 222, 255)     # RGB(255,222,114) 箭头尾点

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print("  %-4s %-40s %s" % ("PASS" if ok else "FAIL", name, detail))


def base(outside=(70, 150, 70)):
    """圆盘外画成亮色 3D 世界, 圆内是深色地图"""
    roi = np.full((Hh, W, 3), outside, np.uint8)
    cv2.circle(roi, (int(round(CX)), int(round(CY))), int(R * 0.985),
               (16, 16, 16), -1, cv2.LINE_AA)
    # 干扰: 深蓝图标 (不等于路线色, 必须忽略)
    cv2.circle(roi, (int(CX + 38), int(CY + 40)), 7, (160, 120, 15), -1)
    # 干扰: 饱和橙黄图标 (S 高, 不能被当成箭头)
    cv2.circle(roi, (int(CX - 44), int(CY - 35)), 6, (0, 140, 255), -1, cv2.LINE_AA)
    return roi


def road(roi, vertical=True, width=15, color=GRAY_BGR, off=0):
    if vertical:
        cv2.line(roi, (int(CX + off), 0), (int(CX + off), Hh), color, width)
    else:
        cv2.line(roi, (0, int(CY - off)), (W, int(CY - off)), color, width)


def draw_route(roi, color, width=5):
    """前方一条向上再右弯的路线"""
    pts = []
    for k in range(-6, 11):
        x = CX + (0 if k <= 0 else 0.55 * k * k)
        y = CY - k * 7.0
        pts.append((int(x), int(y)))
    for k in range(1, 9):
        x = CX + 0.55 * 60 + 0.55 * (k * 7.0) ** 2 / 60.0
        pts.append((int(min(W - 4, x)), int(CY - 70 - k * 7.0)))
    cv2.polylines(roi, [np.array(pts, np.int32)], False, color, width,
                  cv2.LINE_AA)


def draw_arrow(roi, head_deg=0.0, at=None):
    x, y = at if at else (CX, CY)
    hd = math.radians(head_deg)
    dx, dy = math.sin(hd), -math.cos(hd)
    px, py = -dy, dx
    tip = (x + dx * 12, y + dy * 12)
    b1 = (x - dx * 10 + px * 8, y - dy * 10 + py * 8)
    b2 = (x - dx * 10 - px * 8, y - dy * 10 - py * 8)
    cv2.fillPoly(roi, [np.array([[tip, b1, b2]], np.int32)], ARROW_BGR)
    cv2.circle(roi, (int(x - dx * 9), int(y - dy * 9)), 3, TAIL_BGR, -1)


def weather(img, gain=(1.0, 1.0, 1.0), bias=0.0, noise=0.0, seed=0):
    """模拟不同天气/时间的整体偏色与噪声"""
    out = img.astype(np.float32) * np.array(gain, np.float32) + bias
    if noise:
        rng = np.random.RandomState(seed)
        out += rng.normal(0, noise, out.shape)
    return np.clip(out, 0, 255).astype(np.uint8)


def run(scene, frames=14):
    mm = H.MiniMap()
    oks, heads, cts = 0, [], []
    out = None
    for _ in range(frames):
        out = mm.update(scene)
        heads.append(out["head"])
        cts.append(out["ct"])
        if out["ok"]:
            oks += 1
    return oks, heads, cts, out


print("=" * 66)
print("HT_Drive 识别自检 (合成图按实机实测值)")
print("=" * 66)

# ---------- 1 蓝导航线 ----------
print("\n[1] 蓝导航线 #0FD4FF")
SCENE = base()
road(SCENE)
draw_route(SCENE, BLUE_BGR)
draw_arrow(SCENE, 0.0)
oks, heads, cts, out = run(SCENE)
check("蓝线可识别", out["n_blue"] >= 60, "蓝像素 %d" % out["n_blue"])
check("出目标", oks >= 12, "出目标 %d/14" % oks)
check("中线路径足够长", len(out["route"]) >= 5, "%d 点" % len(out["route"]))
check("本帧灰电平≈86", abs(out["cal"]["gray"] - 86) <= 6,
      "灰=%.0f 背景=%.0f" % (out["cal"]["gray"], out["cal"]["bg"]))
got = [h for h in heads if h is not None]
check("箭头方向稳定", float(np.std(got)) < 4.0, "标准差 %.2f°" % float(np.std(got)))

# ---------- 2 只有灰线 ----------
print("\n[2] 灰线道路 (无导航线)")
SCENE = base()
road(SCENE)
draw_arrow(SCENE, 0.0)
oks, heads, cts, out = run(SCENE)
check("灰线可识别", out["src"] == "灰线", "src=%s 灰像素 %d" % (out["src"], out["n_gray"]))
check("灰线出目标", oks >= 12, "出目标 %d/14" % oks)
check("灰线横向≈0", out["ct"] is not None and abs(out["ct"]) <= 2.5,
      "ct=%.1f" % (out["ct"] if out["ct"] is not None else 9))

# ---------- 3 横向偏移必须纠 ----------
print("\n[3] 横向偏移纠偏 (平行行驶必须纠)")
for off_px in (6, 12, 22):
    SCENE = base()
    road(SCENE)
    draw_arrow(SCENE, 0.0, at=(CX - off_px, CY))
    mm = H.MiniMap()
    for _ in range(4):
        out = mm.update(SCENE)
    e = out["err"]
    ct = out["ct"]
    check("偏左 %dpx 时朝右打 (err>0)" % off_px, e is not None and e > 3.0,
          "err=%.1f° ct=%.1f" % (e if e is not None else 0,
                                 ct if ct is not None else 0))
# 对照: 在线上时不能乱打
SCENE = base()
road(SCENE)
draw_arrow(SCENE, 0.0)
mm = H.MiniMap()
for _ in range(4):
    out = mm.update(SCENE)
check("在线上时 err≈0", out["err"] is not None and abs(out["err"]) < 4.0,
      "err=%.1f°" % (out["err"] or 0))

# ---------- 4 黄任务线 ----------
print("\n[4] 黄任务线 #DBBF0A")
SCENE = base()
road(SCENE)
draw_route(SCENE, YELLOW_BGR)
draw_arrow(SCENE, 0.0)
oks, heads, cts, out = run(SCENE)
check("黄线可识别", out["src"] == "黄线", "src=%s 黄像素 %d" % (out["src"], out["n_yellow"]))
check("黄线出目标", oks >= 10, "出目标 %d/14" % oks)

# ---------- 5 箭头方向 ----------
print("\n[5] 箭头方向精度")
for head in (0, 45, 90, 135, 180, -90, -45):
    SCENE = base()
    road(SCENE)
    draw_route(SCENE, BLUE_BGR)
    draw_arrow(SCENE, head)
    mm = H.MiniMap()
    for _ in range(3):
        out = mm.update(SCENE)
    err = None if out["head"] is None else abs(H.wrap180(out["head"] - head))
    check("箭头 %4d°" % head, err is not None and err <= 12.0,
          "误差 %.1f°" % (err if err is not None else 999))

# ---------- 6 干扰与边界 ----------
print("\n[6] 干扰与边界")
SCENE = base()
draw_arrow(SCENE, 0.0)
mm = H.MiniMap()
out = mm.update(SCENE)
check("没有路线时不转向", not out["ok"], "ok=%s src=%s" % (out["ok"], out["src"]))
check("深蓝图标不误识别", out["n_blue"] == 0, "蓝 %d" % out["n_blue"])

SCENE = base()
# 隧道: 路线只在远处, 与箭头不连通
r2 = SCENE.copy()
draw_route(r2, BLUE_BGR)
mask = np.zeros((Hh, W), np.uint8)
cv2.circle(mask, (int(CX), int(CY)), int(R * 0.5), 255, -1)
r2[mask > 0] = SCENE[mask > 0]
SCENE = r2
draw_arrow(SCENE, 0.0)
mm = H.MiniMap()
oks, heads, cts, out = run(SCENE)
check("隧道(断开)不乱转向", not out["ok"], "ok=%s src=%s" % (out["ok"], out["src"]))

# 圆外世界里的蓝线不能算进来 (只认小地图圆内)
SCENE = base()
road(SCENE)
cv2.line(SCENE, (int(CX + R + 30), 0), (int(CX + R + 30), Hh), BLUE_BGR, 6)
draw_arrow(SCENE, 0.0)
mm = H.MiniMap()
out = mm.update(SCENE)
check("圆盘外的蓝线不计入", out["n_blue"] == 0, "蓝 %d" % out["n_blue"])

# ---------- 7 天气 / 光照 自校准 ----------
print("\n[7] 天气/时间自适应 (同一场景换光照)")
for tag, gain, bias, noise in (
        ("阴天偏冷", (0.80, 0.92, 1.06), 0, 3),
        ("黄昏偏暖", (1.10, 1.02, 0.86), 6, 3),
        ("雨天低对比", (0.72, 0.74, 0.76), 14, 6),
        ("强光过曝", (1.20, 1.18, 1.12), 18, 2)):
    SCENE = weather(base(), gain, bias, noise, seed=hash(tag) % 1000)
    road(SCENE)
    draw_route(SCENE, BLUE_BGR)
    draw_arrow(SCENE, 0.0)
    oks, heads, cts, out = run(SCENE)
    check("%s 仍能识别" % tag, oks >= 11 and out["n_blue"] >= 40,
          "出目标 %d/14 蓝 %d 灰 %.0f" % (oks, out["n_blue"], out["cal"]["gray"]))

# ---------- 8 性能 ----------
print("\n[8] 单帧耗时")
SCENE = base()
road(SCENE)
draw_route(SCENE, BLUE_BGR)
draw_arrow(SCENE, 0.0)
mm = H.MiniMap()
t0 = __import__("time").perf_counter()
for _ in range(30):
    mm.update(SCENE)
ms = (__import__("time").perf_counter() - t0) / 30 * 1000
check("单帧 <12ms (30fps 有余量)", ms < 12.0, "%.2fms/帧" % ms)

print("\n" + "=" * 66)
bad = [r for r in RESULTS if not r[1]]
print("总计 %d 项: %d 通过, %d 失败"
      % (len(RESULTS), len(RESULTS) - len(bad), len(bad)))
for n, _o, d in bad:
    print("  失败: %s  %s" % (n, d))
print("=" * 66)
sys.exit(1 if bad else 0)

