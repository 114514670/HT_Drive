# -*- coding: utf-8 -*-
"""在真实截图/真实抓帧上跑识别, 输出可视化 + 数据

    python tools/bench.py <图片或目录> [...]        # 静态复验
    python tools/bench.py --live [帧数]             # 实机抓帧 (需管理员+游戏前台)

输出:
  每帧 src / 箭头朝向 / 横向偏移 / 偏差 / 像素数
  汇总识别率、朝向标准差、横向偏移范围、单帧耗时
  可视化写到当前目录 bench_out/
"""
import ctypes
import glob
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import HT_Drive as H  # noqa: E402

OUT = os.path.join(ROOT, "bench_out")
os.makedirs(OUT, exist_ok=True)


def imread(p):
    return cv2.imdecode(np.fromfile(p, np.uint8), cv2.IMREAD_COLOR)


def roi_of(img):
    h, w = img.shape[:2]
    if h == 486 and w == 480:
        return img
    return img[:int(h * 0.45), :int(w * 0.25)]


def analyze(frames, tag):
    mm = H.MiniMap()
    rows, times = [], []
    for i, roi in enumerate(frames):
        t = time.perf_counter()
        out = mm.update(roi)
        times.append((time.perf_counter() - t) * 1000)
        rows.append(out)
        vis = roi.copy()
        c, r = out["center"], out["radius"]
        cv2.circle(vis, (int(c[0]), int(c[1])), int(r), (90, 90, 90), 1)
        pts = out.get("route")
        if pts is not None and len(pts) >= 2:
            cv2.polylines(vis, [np.array([[int(a), int(b)] for a, b in pts], np.int32)],
                          False, (0, 0, 255), 2)
        if out.get("dot"):
            cv2.circle(vis, (int(out["dot"][0]), int(out["dot"][1])), 5, (255, 255, 255), 1)
            if out.get("tip"):
                cv2.arrowedLine(vis, (int(out["dot"][0]), int(out["dot"][1])),
                                (int(out["tip"][0]), int(out["tip"][1])), (0, 255, 0), 2)
        if out.get("target"):
            cv2.circle(vis, (int(out["target"][0]), int(out["target"][1])), 7, (255, 212, 15), 1)
        cv2.putText(vis, "%s ok=%d %s ct=%s err=%s" % (
            out["src"], out["ok"], "-" if out["head"] is None else "%.0f" % out["head"],
            "-" if out["ct"] is None else "%.1f" % out["ct"],
            "-" if out["err"] is None else "%.1f" % out["err"]),
            (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        cv2.imwrite(os.path.join(OUT, "%s_%02d.png" % (tag, i)), vis)
        # 箭头放大图: 用肉眼核对"尖端=朝向"是否成立
        if out.get("dot"):
            dx, dy = int(out["dot"][0]), int(out["dot"][1])
            x0, y0 = max(0, dx - 20), max(0, dy - 20)
            z = roi[y0:y0 + 40, x0:x0 + 40]
            if z.size:
                zb = cv2.resize(z, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
                if out.get("tip"):
                    cv2.arrowedLine(zb, ((dx - x0) * 8 + 4, (dy - y0) * 8 + 4),
                                    (int((out["tip"][0] - x0) * 8),
                                     int((out["tip"][1] - y0) * 8)),
                                    (0, 255, 0), 2, tipLength=0.3)
                cv2.imwrite(os.path.join(OUT, "%s_%02d_arrow.png" % (tag, i)), zb)

    ok = sum(1 for o in rows if o["ok"])
    heads = [o["head"] for o in rows if o["head"] is not None]
    cts = [o["ct"] for o in rows if o["ct"] is not None]
    print("\n[%s] %d 帧" % (tag, len(rows)))
    print("  箭头识别 %d/%d  出目标 %d/%d" % (len(heads), len(rows), ok, len(rows)))
    for i, o in enumerate(rows):
        print("   #%02d %-8s ok=%-5s head=%-6s ct=%-6s err=%-6s B%-5d Y%-4d G%-5d 灰电平%.0f"
              % (i, o["src"], o["ok"],
                 "-" if o["head"] is None else "%.1f" % o["head"],
                 "-" if o["ct"] is None else "%.1f" % o["ct"],
                 "-" if o["err"] is None else "%.1f" % o["err"],
                 o["n_blue"], o["n_yellow"], o["n_gray"], o["cal"].get("gray", 0)))
    if heads:
        print("  朝向范围 %.1f°  标准差 %.2f°" % (
            max(heads) - min(heads), float(np.std(heads))))
    if cts:
        print("  横向偏移 中位 %.1fpx  范围 %.1f..%.1f  |中位|=%.1fpx" % (
            float(np.median(cts)), min(cts), max(cts),
            abs(float(np.median(cts)))))
    print("  单帧耗时 平均 %.2fms 最大 %.2fms" % (
        float(np.mean(times)), float(np.max(times))))
    return rows


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == "--live":
        n = int(sys.argv[2]) if len(sys.argv) > 2 else 60
        hwnd = H.find_game_window()
        if not hwnd:
            print("没找到游戏窗口")
            return 2
        H.to_front(hwnd)
        time.sleep(0.6)
        g = H.Grab()
        frames = []
        try:
            for _ in range(n):
                roi, _bb = g.roi(hwnd, 0.25, 0.45)
                frames.append(roi)
                time.sleep(1 / 60.0)
        finally:
            g.close()
        analyze(frames, "live")
        return 0

    paths = []
    for a in sys.argv[1:]:
        paths += sorted(glob.glob(a)) if any(ch in a for ch in "*?") else [a]
    if not paths:
        print("用法: python tools/bench.py <图片...> | --live [帧数]")
        return 2
    for p in paths:
        img = imread(p)
        if img is None:
            print("跳过(读不了):", p)
            continue
        analyze([roi_of(img)], os.path.splitext(os.path.basename(p))[0])
    return 0


if __name__ == "__main__":
    sys.exit(main())
