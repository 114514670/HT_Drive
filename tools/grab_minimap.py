# -*- coding: utf-8 -*-
"""实机抓图 + 色号统计, 用于校准识别参数。

用法:
    python tools/grab_minimap.py                 # 默认 ROI 25% x 45%
    python tools/grab_minimap.py 0.25 0.45       # 自定义 ROI 比例

会:
  1. 把游戏窗口切到前台
  2. 截取小地图区域, 存到 桌面\\小地图_时间.png
  3. 打印精确色号匹配计数 (只认 (15,212,255) 和 (219,191,10))
  4. 打印色号连通块列表, 便于判断"路线在哪、有没有被误识别"

前提: 游戏已启动; 按键注入类程序最好以管理员身份运行才能抓准前台窗口。
"""
import ctypes
import ctypes.wintypes as wt
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import HT_Drive as H  # noqa: E402

FW, FH = 0.25, 0.45
if len(sys.argv) >= 3:
    FW, FH = float(sys.argv[1]), float(sys.argv[2])

hwnd = H.find_game_window()
if not hwnd:
    print("没找到游戏窗口。先把《异环》打开并切到前台。")
    sys.exit(1)

buf = ctypes.create_unicode_buffer(256)
H.user32.GetWindowTextW(hwnd, buf, 256)
print("窗口:", buf.value, "hwnd =", hwnd)

H.to_front(hwnd)
time.sleep(0.8)

g = H.Grab()
try:
    roi, bb = g.roi(hwnd, FW, FH)
finally:
    g.close()

p = os.path.join(os.path.expanduser("~"), "Desktop",
                 time.strftime("小地图_%Y%m%d_%H%M%S.png"))
cv2.imwrite(p, roi)
print("已保存:", p, roi.shape)

BLUE = (255, 212, 15)      # RGB(15,212,255) #0FD4FF
YELLOW = (10, 191, 219)    # RGB(219,191,10) #DBBF0A

print("\n=== 精确色号匹配 (逐通道完全相等) ===")
for name, bgr in (("蓝导航线 #0FD4FF", BLUE), ("黄任务线 #DBBF0A", YELLOW)):
    m = cv2.inRange(roi, bgr, bgr)
    n = cv2.countNonZero(m)
    print("%-18s 像素 = %d" % (name, n))
    if n == 0:
        continue
    cnt, lab, st, ce = cv2.connectedComponentsWithStats(m, 8)
    items = sorted(
        [(int(st[i, cv2.CC_STAT_AREA]), round(float(ce[i][0]), 1),
          round(float(ce[i][1]), 1))
         for i in range(1, cnt) if st[i, cv2.CC_STAT_AREA] >= 10],
        reverse=True)[:10]
    for a, x, y in items:
        print("   面积 %5d  质心 (%6.1f, %6.1f)" % (a, x, y))

print("\n=== 小地图圆参考 (1920x1080 实测, 与 HT_Drive.MiniMap.GEO 一致) ===")
hh, ww = roi.shape[:2]
print("center = (%.1f, %.1f)  radius = %.1f"
      % (0.3260 * ww, 0.2839 * hh, 0.2099 * hh))

print("\n=== 跑一遍完整识别 ===")
mm = H.MiniMap()
out = mm.update(roi)
print("src=%s  蓝=%d  黄=%d  ok=%s  方向=%s  偏差=%s  路线点=%d"
      % (out["src"], out["n_blue"], out["n_yellow"], out["ok"],
         None if out["head"] is None else round(out["head"], 1),
         None if out["err"] is None else round(out["err"], 1),
         len(out["route"])))
if out["dot"] is not None:
    print("箭头位置 = (%.1f, %.1f)" % out["dot"])
