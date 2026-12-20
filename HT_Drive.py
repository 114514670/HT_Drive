# -*- coding: utf-8 -*-
r"""
小地图循迹 LCC (合并版) — 只做三件事:
  1) 只截屏幕左上角小地图区域, 按色号精确识别: 蓝导航线 / 黄任务线 / 玩家箭头
  2) 识别到什么就叠加层画什么 (原始像素位置, 不做坐标换算)
  3) 只控 A/D 转向: 箭头方向对齐路线方向; 严格模式额外把车拉回线上

不做的: 智能驾驶 / AEB / AES / AE 标注 / 主画面障碍识别 / 油门刹车
油门刹车永远归你, 自动只碰 A 和 D 两个键。

色号 (RGB, 只认这两种路线, 其他一律不识别):
  蓝导航线  #0FD4FF = 15,212,255
  黄任务线  #DBBF0A = 219,191,10

开关:
  平行行驶   关=严格贴线(横向纠偏)   开=只对齐方向, 不拉回车道
  色号偏移   关=只认完全相同的色号   开=允许每通道 ±1
  叠加层     把识别结果画在游戏画面上
"""
import ctypes
import ctypes.wintypes as wt
import math
import os
import queue
import sys
import threading
import time
import traceback

import cv2
import mss
import numpy as np
import tkinter as tk

if getattr(sys, "frozen", False):
    BASE = os.path.dirname(sys.executable)
else:
    BASE = os.path.dirname(os.path.abspath(__file__))
# 诊断日志写到 %APPDATA%\HT_Drive, 更新替换程序目录时不会丢
DIAG_PATH = os.path.join(
    os.environ.get("APPDATA") or os.path.expanduser("~"),
    "HT_Drive", "diag.log")


class _Diag:
    """轻量诊断日志: 主线程心跳 + 卡住时自动转储各线程栈"""

    def __init__(self):
        self.f = None
        self.t0 = time.time()

    def _open(self):
        if self.f is not None:
            return
        try:
            os.makedirs(os.path.dirname(DIAG_PATH), exist_ok=True)
            if os.path.exists(DIAG_PATH) and os.path.getsize(DIAG_PATH) > 1000000:
                os.remove(DIAG_PATH)
            self.f = open(DIAG_PATH, "a", encoding="utf-8", buffering=1)
        except Exception:
            self.f = None

    def log(self, *a):
        self._open()
        if self.f is None:
            return
        try:
            self.f.write("%s [%6.2f] %s\n" % (
                time.strftime("%H:%M:%S"), time.time() - self.t0,
                " ".join(str(x) for x in a)))
        except Exception:
            pass


DIAG = _Diag()
_HB = [time.time()]          # 主线程最近一次活着的时间戳


def start_watchdog():
    """主线程超过 1.5s 没动静就把所有线程的栈写进 diag.log"""
    main_tid = threading.get_ident()
    last = [0.0]

    def loop():
        while True:
            time.sleep(0.5)
            age = time.time() - _HB[0]
            if age > 1.5 and time.time() - last[0] > 3.0:
                last[0] = time.time()
                DIAG.log("!!! 主线程 %.1fs 无响应, 线程栈:" % age)
                try:
                    names = {t.ident: t.name for t in threading.enumerate()}
                    frames = sys._current_frames()
                    fr = frames.get(main_tid)
                    if fr is not None:
                        for ln in traceback.format_stack(fr, limit=10):
                            DIAG.log("  MAIN " + ln.strip().replace("\n", " | "))
                    for tid, f2 in frames.items():
                        if tid == main_tid:
                            continue
                        DIAG.log("  -- %s(%s)" % (names.get(tid, "?"), tid))
                        for ln in traceback.format_stack(f2, limit=6):
                            DIAG.log("     " + ln.strip().replace("\n", " | "))
                except Exception as e:
                    DIAG.log("  dump err", e)

    threading.Thread(target=loop, daemon=True, name="watchdog").start()

# ---------------- 按键 ----------------
VK = {"a": 0x41, "d": 0x44, "w": 0x57, "s": 0x53, "space": 0x20}

user32 = ctypes.windll.user32
gdi32 = ctypes.windll.gdi32
user32.IsWindow.argtypes = [wt.HWND]
user32.GetAsyncKeyState.restype = ctypes.c_short
user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
user32.GetWindowLongW.restype = ctypes.c_long
user32.GetWindowLongW.argtypes = [wt.HWND, ctypes.c_int]
user32.SetWindowLongW.restype = ctypes.c_long
user32.SetWindowLongW.argtypes = [wt.HWND, ctypes.c_int, ctypes.c_long]
user32.SetWindowPos.restype = ctypes.c_bool
user32.SetWindowPos.argtypes = [wt.HWND, wt.HWND, ctypes.c_int, ctypes.c_int,
                                ctypes.c_int, ctypes.c_int, ctypes.c_uint]
user32.GetAncestor.restype = wt.HWND
user32.GetAncestor.argtypes = [wt.HWND, ctypes.c_uint]
user32.GetForegroundWindow.restype = wt.HWND

SWP_NOSIZE, SWP_NOMOVE, SWP_NOACTIVATE = 0x0001, 0x0002, 0x0010
GWL_EXSTYLE = -20
WS_EX_LAYERED, WS_EX_TRANSPARENT = 0x00080000, 0x00000020
WS_EX_NOACTIVATE, WS_EX_TOOLWINDOW = 0x08000000, 0x00000080
WS_EX_TOPMOST = 0x00000008
WS_POPUP = 0x80000000


class _BMIH(ctypes.Structure):
    _fields_ = [("biSize", wt.DWORD), ("biWidth", wt.LONG),
                ("biHeight", wt.LONG), ("biPlanes", wt.WORD),
                ("biBitCount", wt.WORD), ("biCompression", wt.DWORD),
                ("biSizeImage", wt.DWORD), ("biXPelsPerMeter", wt.LONG),
                ("biYPelsPerMeter", wt.LONG), ("biClrUsed", wt.DWORD),
                ("biClrImportant", wt.DWORD)]


class _BLEND(ctypes.Structure):
    _fields_ = [("BlendOp", ctypes.c_ubyte), ("BlendFlags", ctypes.c_ubyte),
                ("SourceConstantAlpha", ctypes.c_ubyte),
                ("AlphaFormat", ctypes.c_ubyte)]


user32.CreateWindowExW.restype = wt.HWND
user32.CreateWindowExW.argtypes = [
    wt.DWORD, wt.LPCWSTR, wt.LPCWSTR, wt.DWORD, ctypes.c_int, ctypes.c_int,
    ctypes.c_int, ctypes.c_int, wt.HWND, wt.HMENU, wt.HINSTANCE, wt.LPVOID]
user32.ShowWindow.argtypes = [wt.HWND, ctypes.c_int]
user32.DestroyWindow.argtypes = [wt.HWND]
user32.GetDC.restype = wt.HDC
user32.GetDC.argtypes = [wt.HWND]
user32.ReleaseDC.argtypes = [wt.HWND, wt.HDC]
user32.UpdateLayeredWindow.restype = wt.BOOL
user32.UpdateLayeredWindow.argtypes = [
    wt.HWND, wt.HDC, ctypes.POINTER(wt.POINT), ctypes.POINTER(wt.SIZE),
    wt.HDC, ctypes.POINTER(wt.POINT), wt.DWORD, ctypes.POINTER(_BLEND),
    wt.DWORD]
gdi32.CreateCompatibleDC.restype = wt.HDC
gdi32.CreateCompatibleDC.argtypes = [wt.HDC]
gdi32.CreateDIBSection.restype = wt.HBITMAP
gdi32.CreateDIBSection.argtypes = [
    wt.HDC, ctypes.POINTER(_BMIH), ctypes.c_uint, ctypes.POINTER(ctypes.c_void_p),
    wt.HANDLE, wt.DWORD]
gdi32.SelectObject.restype = wt.HGDIOBJ
gdi32.SelectObject.argtypes = [wt.HDC, wt.HGDIOBJ]
gdi32.DeleteObject.argtypes = [wt.HGDIOBJ]
gdi32.DeleteDC.argtypes = [wt.HDC]
user32.PeekMessageW.restype = wt.BOOL
user32.PeekMessageW.argtypes = [ctypes.POINTER(wt.MSG), wt.HWND, ctypes.c_uint,
                                ctypes.c_uint, ctypes.c_uint]
user32.TranslateMessage.argtypes = [ctypes.POINTER(wt.MSG)]
user32.DispatchMessageW.argtypes = [ctypes.POINTER(wt.MSG)]


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def bearing(dx, dy):
    """屏幕坐标(右+ 下+) -> 方位角, 0=正上, +90=右"""
    return math.degrees(math.atan2(dx, -dy))


# ---------------- 窗口 ----------------
def _own_title(t):
    return ("自驾" in t) or ("LCC" in t) or ("助手" in t)


def find_game_window():
    """优先标题含"异环"的窗口; 否则取客户区最大的可见窗口"""
    proc = ctypes.WINFUNCTYPE(ctypes.c_bool, wt.HWND, wt.LPARAM)
    cand = []

    def cb(hwnd, _):
        if not user32.IsWindowVisible(hwnd):
            return True
        buf = ctypes.create_unicode_buffer(256)
        user32.GetWindowTextW(hwnd, buf, 256)
        t = buf.value
        if not t or _own_title(t):
            return True
        r = wt.RECT()
        user32.GetClientRect(hwnd, ctypes.byref(r))
        if r.right < 960 or r.bottom < 540:
            return True
        cand.append((1 if "异环" in t else 0, r.right * r.bottom, hwnd))
        return True

    user32.EnumWindows(proc(cb), 0)
    if not cand:
        return None
    cand.sort(reverse=True)
    return cand[0][2]


def client_bbox(hwnd):
    r = wt.RECT()
    user32.GetClientRect(hwnd, ctypes.byref(r))
    p = wt.POINT(0, 0)
    user32.ClientToScreen(hwnd, ctypes.byref(p))
    return p.x, p.y, r.right, r.bottom


def to_front(hwnd):
    try:
        user32.keybd_event(0x12, 0, 0, 0)
        user32.keybd_event(0x12, 0, 2, 0)
        user32.SetForegroundWindow(hwnd)
    except Exception:
        pass


# ---------------- 按键 (只允许这五个) ----------------
_pressed = set()
_lock = threading.Lock()


def key_down(k):
    with _lock:
        if k not in _pressed:
            user32.keybd_event(VK[k], 0, 0, 0)
            _pressed.add(k)


def key_up(k):
    with _lock:
        if k in _pressed:
            user32.keybd_event(VK[k], 0, 2, 0)
            _pressed.discard(k)


def release_steer():
    key_up("a")
    key_up("d")


def release_all():
    with _lock:
        for k in list(_pressed):
            user32.keybd_event(VK[k], 0, 2, 0)
        _pressed.clear()


class Grab:
    def __init__(self):
        self.sct = mss.MSS()

    def roi(self, hwnd, frac_w, frac_h):
        """只截左上角那块"""
        bb = client_bbox(hwnd)
        w, h = bb[2], bb[3]
        rw, rh = int(w * frac_w), int(h * frac_h)
        raw = np.array(self.sct.grab({"left": bb[0], "top": bb[1],
                                      "width": rw, "height": rh}))
        return raw[:, :, :3], (bb[0], bb[1], rw, rh)

    def close(self):
        try:
            self.sct.close()
        except Exception:
            pass


# ---------------- 小地图感知 ----------------
class MiniMap:
    """ROI 内全是色号匹配, 没有任何 HSV 范围/形状阈值"""

    def __init__(self):
        self.tol = 0
        self.heading = None
        self._last_dot = None
        self._r_hist = {}
        self._pending = None
        self._pending_n = 0
        self.center = (0.0, 0.0)
        self.radius = 1.0

    # --- 圆心: 实测 1920x1080 时 ROI 480x486 -> (135,133) r≈110 ---
    def _disc(self, roi):
        H, W = roi.shape[:2]
        self.center = (0.2820 * W, 0.2740 * H)
        self.radius = 0.2250 * H

    # --- 严格色号: 默认逐通道完全相等, 只认这两种路线 ---
    # 蓝导航线 RGB(15,212,255) -> BGR(255,212,15)
    # 黄任务线 RGB(219,191,10) -> BGR(10,191,219)
    def _masks(self, roi):
        t = 1 if self.tol else 0
        blue = cv2.inRange(roi, np.array([255 - t, 212 - t, max(0, 15 - t)], np.uint8),
                           np.array([255, 212 + t, 15 + t], np.uint8))
        yellow = cv2.inRange(roi, np.array([max(0, 10 - t), 191 - t, 219 - t], np.uint8),
                             np.array([10 + t, 191 + t, 219 + t], np.uint8))
        return blue, yellow

    # --- 箭头: HSV 黄度 + 亮度渐变, 不依赖某个精确色号 ---
    def _arrow(self, roi, cx, cy, r):
        x0 = int(max(0, cx - r))
        x1 = int(min(roi.shape[1], cx + r))
        y0 = int(max(0, cy - r))
        y1 = int(min(roi.shape[0], cy + r))
        win = roi[y0:y1, x0:x1]
        if win.size == 0:
            return None
        hsv = cv2.cvtColor(win, cv2.COLOR_BGR2HSV)
        # 实测箭头: 主体 RGB(255,231,149) S≈106 / 尾点 RGB(255,222,114) S≈141
        # 比地图图标(橙黄, S 常>180)淡得多, 用 S 上限把它们挡掉
        m = cv2.inRange(hsv, np.array([16, 45, 175], np.uint8),
                        np.array([30, 168, 255], np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        if cv2.countNonZero(m) < 40:
            return None
        n, lab, st, ce = cv2.connectedComponentsWithStats(m, 8)
        best = None
        for i in range(1, n):
            a = int(st[i, cv2.CC_STAT_AREA])
            if a < 55 or a > 700:
                continue
            w = int(st[i, cv2.CC_STAT_WIDTH])
            h = int(st[i, cv2.CC_STAT_HEIGHT])
            if w < 6 or h < 6 or max(w, h) > 4 * min(w, h):
                continue
            # 地图图标是饱和橙黄(S 到 255), 箭头最饱和也只有 ~145
            s_hi = float(np.percentile(hsv[lab == i][:, 1], 92))
            if s_hi > 172:
                continue
            gx, gy = ce[i][0] + x0, ce[i][1] + y0
            if math.hypot(gx - cx, gy - cy) > self.radius:
                continue
            # 上一帧位置优先(时间跟踪), 跳太远的块直接排除, 避免帧间换目标
            if self._last_dot is not None:
                dd = math.hypot(gx - self._last_dot[0], gy - self._last_dot[1])
                if dd > 0.4 * self.radius:
                    continue
                score = dd - a * 0.02
            else:
                score = math.hypot(gx - cx, gy - cy) - a * 0.02
            if best is None or score < best[0]:
                best = (score, i, gx, gy)
        if best is None:
            return None
        _, idx, gx, gy = best
        mm = lab == idx
        ys, xs = np.nonzero(mm)
        if len(xs) < 8:
            return None
        mx, my = float(xs.mean()), float(ys.mean())
        cxx = xs.astype(np.float32) - mx
        cyy = ys.astype(np.float32) - my
        # 朝向: 箭头=三角形, 窄的那一端是尖端。用主轴两端垂直宽度判断
        cov = np.cov(np.column_stack((cxx, cyy)).T)
        ev, evec = np.linalg.eigh(cov)
        vx = float(evec[0, int(np.argmax(ev))])
        vy = float(evec[1, int(np.argmax(ev))])
        t = cxx * vx + cyy * vy
        q = cxx * (-vy) + cyy * vx
        lo = t <= np.percentile(t, 30)
        hi = t >= np.percentile(t, 70)
        w_lo = float(np.std(q[lo])) if lo.any() else 0.0
        w_hi = float(np.std(q[hi])) if hi.any() else 0.0
        if abs(w_hi - w_lo) > 0.2:
            if w_lo < w_hi:
                vx, vy = -vx, -vy      # 窄端在 -t 侧
        else:
            # 太对称: 用离质心最远的像素(尖端/尾点二选一, 结合宽度再定)
            far = np.argsort(-(cxx * cxx + cyy * cyy))[:max(1, len(xs) // 8)]
            fx, fy = float(cxx[far].mean()), float(cyy[far].mean())
            if fx * vx + fy * vy < 0:
                vx, vy = -vx, -vy
        ln = math.hypot(vx, vy)
        if ln < 1e-6:
            return None
        vx, vy = vx / ln, vy / ln
        dot = (x0 + mx, y0 + my)
        self._last_dot = dot
        tip = (dot[0] + vx * 9.0, dot[1] + vy * 9.0)
        return dot, tip, bearing(vx, vy)

    def update(self, roi):
        """返回 dict: 路线点/箭头/目标/偏差/源"""
        out = {"ok": False, "src": "无", "route": [], "dot": None, "tip": None,
               "head": None, "target": None, "err": None, "tangent": None,
               "n_blue": 0, "n_yellow": 0, "center": (0, 0), "radius": 0}
        self._disc(roi)
        cx, cy = self.center
        R = self.radius
        out["center"] = (cx, cy)
        out["radius"] = R

        blue, yellow = self._masks(roi)
        out["n_blue"] = cv2.countNonZero(blue)
        out["n_yellow"] = cv2.countNonZero(yellow)
        road = blue
        out["src"] = "蓝线"
        if out["n_blue"] < 30:
            if out["n_yellow"] < 30:
                out["src"] = "无"
                self.heading = None
                self._last_dot = None
                self._r_hist.clear()
                return out
            road = yellow
            out["src"] = "黄线"

        res = self._arrow(roi, cx, cy, max(16.0, 0.96 * R))
        if res is None:
            return out
        dot, tip, raw_head = res
        out["dot"] = dot

        # 方向平滑: 小幅变化直接跟随, 大跳变要连续两帧一致才认
        if self.heading is None:
            self.heading = raw_head
        else:
            diff = wrap180(raw_head - self.heading)
            if abs(diff) > 50.0:
                if self._pending is not None and abs(
                        wrap180(raw_head - self._pending)) < 25.0:
                    self._pending_n += 1
                else:
                    self._pending_n = 1
                self._pending = raw_head
                if self._pending_n < 2:
                    return self._finish(out, self.heading, dot, tip, road)
                self.heading = raw_head
                self._pending = None
                self._pending_n = 0
            else:
                self._pending = None
                self._pending_n = 0
                self.heading = wrap180(self.heading + 0.28 * diff)
        out["tip"] = tip
        return self._finish(out, self.heading, dot, tip, road)

    def _connected_road(self, road, dot):
        """只保留与玩家所在位置连通的那段路线: 断开的另一段路(隧道/别的路段)不参与转向"""
        n, lab, st, _ce = cv2.connectedComponentsWithStats(road, 8)
        if n <= 1:
            return None
        x, y = int(dot[0]), int(dot[1])
        r = int(max(8.0, 0.13 * self.radius))
        x0, x1 = max(0, x - r), min(lab.shape[1], x + r + 1)
        y0, y1 = max(0, y - r), min(lab.shape[0], y + r + 1)
        if x1 <= x0 or y1 <= y0:
            return None
        keep = set(int(v) for v in np.unique(lab[y0:y1, x0:x1])) - {0}
        keep = {k for k in keep if int(st[k, cv2.CC_STAT_AREA]) >= 30}
        if not keep:
            return None
        return np.isin(lab, sorted(keep)).astype(np.uint8) * 255

    def _finish(self, out, head, dot, tip, road):
        out["head"] = head
        out["tip"] = tip
        if len(np.nonzero(road)[0]) < 8:
            return out
        road = self._connected_road(road, dot)
        if road is None:
            out["src"] = out["src"] + " 不相连"
            return out
        ys, xs = np.nonzero(road)
        if len(xs) < 8:
            return out
        R = self.radius
        dx = xs.astype(np.float32) - dot[0]
        dy = ys.astype(np.float32) - dot[1]
        d = np.hypot(dx, dy)
        m = (d > 0.10 * R) & (d < 0.95 * R)
        if int(m.sum()) < 8:
            return out
        # 按极角每 6° 一档取中位半径: 点位稳定, 不会一帧一个样地闪
        ang = np.degrees(np.arctan2(dx[m], -dy[m]))
        rad = d[m]
        step = 6.0
        bins = np.floor((ang + 180.0) / step).astype(np.int32)
        pts, angs, rads = [], [], []
        for bi in np.unique(bins):
            sel = bins == bi
            if int(sel.sum()) < 1:
                continue
            r_med = float(np.median(rad[sel]))
            prev = self._r_hist.get(int(bi))
            if prev is not None:
                r_med = 0.7 * prev + 0.3 * r_med     # 跨帧平滑, 点不再来回跳
            self._r_hist[int(bi)] = r_med
            a_med = float(np.median(ang[sel]))
            ar = math.radians(a_med)
            pts.append((dot[0] + r_med * math.sin(ar),
                        dot[1] - r_med * math.cos(ar)))
            angs.append(a_med)
            rads.append(r_med)
        if len(pts) < 3:
            return out
        pts = np.array(pts, np.float32)
        rel = (np.array(angs, np.float32) - head + 180.0) % 360.0 - 180.0
        front = np.abs(rel) <= 120.0
        if int(front.sum()) < 3:
            return out
        out["route"] = pts[front]
        rel_f = rel[front]
        rad_f = np.array(rads, np.float32)[front]
        # 目标必须是正前方、且距离够近的一段路; 都没有就直行, 不乱拐
        near = (np.abs(rel_f) < 65.0) & (rad_f <= 0.72 * R)
        if not near.any():
            near = (np.abs(rel_f) < 40.0) & (rad_f <= 0.85 * R)
        if not near.any():
            return out
        idx = np.where(near)[0]
        j = idx[int(np.argmin(np.abs(rel_f[idx])))]
        out["target"] = (float(pts[front][j][0]), float(pts[front][j][1]))
        out["err"] = float(rel_f[j])
        # 切线: 前方点集的回归方向
        p = pts[front]
        c = p - p.mean(axis=0)
        cov = np.cov(c.T)
        w, vec = np.linalg.eigh(cov)
        t = vec[:, int(np.argmax(w))]
        ta = bearing(float(t[0]), float(t[1]))
        if abs(wrap180(ta - head)) > 90:
            ta = wrap180(ta + 180)
        out["tangent"] = ta
        out["ok"] = True
        return out


# ---------------- 控制线程 ----------------
class LCC(threading.Thread):
    def __init__(self, opts):
        super().__init__(daemon=True)
        self.opts = opts              # dict 引用, 界面直接改
        self.stop_evt = threading.Event()
        self.perc = MiniMap()
        self.g = Grab()
        self.err = ""
        self.tele = {"ok": False, "src": "无", "err": None, "head": None,
                     "route": np.zeros((0, 2), np.float32), "dot": None,
                     "tip": None, "target": None, "center": (0, 0),
                     "radius": 0, "fps": 0.0, "bb": (0, 0, 0, 0),
                     "n_blue": 0, "n_yellow": 0, "manual": False}
        self._ema = None
        self._pwm_t = 0.0
        self._fg = True

    def run(self):
        n, t_fps = 0, time.time()
        hwnd, next_find = None, 0.0
        DIAG.log("LCC 线程启动")
        try:
            while not self.stop_evt.is_set():
                tick = time.time()
                # 窗口句柄缓存 1 秒再刷新, 不再每帧枚举所有窗口
                if tick >= next_find or not hwnd or not user32.IsWindow(hwnd):
                    hwnd = find_game_window()
                    next_find = tick + 1.0
                if not hwnd:
                    self.err = "没找到游戏窗口"
                    break
                if user32.GetForegroundWindow() != hwnd:
                    self._fg = False
                    release_steer()
                    time.sleep(0.1)
                    continue
                self._fg = True
                # 玩家自己按着 A/D 时立刻让出控制权
                if self._user_on_wheel():
                    self.tele["manual"] = True
                    self.tele["err"] = None
                    self._ema = None
                    release_steer()
                    time.sleep(0.02)
                    continue
                self.tele["manual"] = False
                self.perc.tol = 1 if self.opts["tol"] else 0
                roi, bb = self.g.roi(hwnd, 0.25, 0.45)
                info = self.perc.update(roi)
                self.tele.update(info)
                self.tele["bb"] = bb

                if info["ok"]:
                    err = info["err"]
                    if self.opts["parallel"]:
                        err = wrap180(info["tangent"] - info["head"])
                    self._ema = err if self._ema is None else (
                        self._ema + 0.55 * wrap180(err - self._ema))
                    e = self._ema
                    dead = 8.0 if self.opts["parallel"] else 2.0
                    duty = 0.0
                    if abs(e) > dead:
                        duty = min(0.85, (abs(e) - dead) / 26.0 + 0.12)
                    self._pwm(e, duty)
                    self.tele["err"] = e
                else:
                    self._ema = None
                    release_steer()
                    self.tele["err"] = None

                n += 1
                if time.time() - t_fps >= 1.0:
                    self.tele["fps"] = n / (time.time() - t_fps)
                    n, t_fps = 0, time.time()
                d = 1.0 / 30.0 - (time.time() - tick)
                if d > 0:
                    time.sleep(d)
        except Exception as e:
            self.err = f"{type(e).__name__}: {e}"
            DIAG.log("LCC 异常:", traceback.format_exc())
        finally:
            DIAG.log("LCC 线程退出 err=%r fps=%.1f" % (self.err, self.tele.get("fps", 0)))
            release_steer()
            self.g.close()

    def _user_on_wheel(self):
        """玩家自己按下 A/D 时让出控制权; 我们自己注入的按键不算"""
        for k in ("a", "d"):
            if (user32.GetAsyncKeyState(VK[k]) & 0x8000) and k not in _pressed:
                return True
        return False

    def _pwm(self, err, duty):
        """数字键做出比例转向: 120ms 一个周期"""
        now = time.time()
        if duty <= 0.0:
            release_steer()
            self._pwm_t = now
            return
        ph = (now - self._pwm_t) % 0.12
        active = ph < 0.12 * duty
        if err > 0:
            if active:
                key_down("d")
                key_up("a")
            else:
                release_steer()
        else:
            if active:
                key_down("a")
                key_up("d")
            else:
                release_steer()

    def stop(self):
        self.stop_evt.set()


# ---------------- 叠加层 ----------------
class Overlay:
    """独立线程 + Win32 分层窗口(UpdateLayeredWindow), 不占用 Tk 主线程"""

    def __init__(self):
        self._lk = threading.Lock()
        self._job = None          # (x, y, w, h, snap) 或 None=隐藏
        self._alive = True
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def show(self, x, y, w, h, snap):
        if self._lk.acquire(timeout=0.05):
            try:
                self._job = (int(x), int(y), int(w), int(h), snap)
            finally:
                self._lk.release()

    def hide(self):
        if self._lk.acquire(timeout=0.05):
            try:
                self._job = None
            finally:
                self._lk.release()

    def close(self):
        self._alive = False

    def _run(self):
        ex = (WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE
              | WS_EX_TOOLWINDOW | WS_EX_TOPMOST)
        hwnd = user32.CreateWindowExW(ex, "STATIC", "", WS_POPUP,
                                      0, 0, 1, 1, None, None, None, None)
        DIAG.log("overlay window hwnd=%s" % hwnd)
        scr = user32.GetDC(None)
        mdc = gdi32.CreateCompatibleDC(scr)
        bmp = old = None
        bits = ctypes.c_void_p()
        size = (0, 0)
        buf = None
        shown = False
        try:
            msg = wt.MSG()
            while self._alive:
                # 抽干消息队列, 避免被系统判成"未响应"
                while user32.PeekMessageW(ctypes.byref(msg), None, 0, 0, 1):
                    user32.TranslateMessage(ctypes.byref(msg))
                    user32.DispatchMessageW(ctypes.byref(msg))
                with self._lk:
                    job = self._job
                if job is None or job[2] <= 0 or job[3] <= 0:
                    if shown:
                        user32.ShowWindow(hwnd, 0)
                        shown = False
                    time.sleep(0.03)
                    continue
                x, y, w, h, snap = job
                if size != (w, h):
                    if bmp is not None:
                        gdi32.SelectObject(mdc, old)
                        gdi32.DeleteObject(bmp)
                    bi = _BMIH()
                    bi.biSize = ctypes.sizeof(_BMIH)
                    bi.biWidth = w
                    bi.biHeight = -h
                    bi.biPlanes = 1
                    bi.biBitCount = 32
                    bmp = gdi32.CreateDIBSection(mdc, ctypes.byref(bi), 0,
                                                 ctypes.byref(bits), None, 0)
                    old = gdi32.SelectObject(mdc, bmp)
                    buf = np.zeros((h, w, 4), np.uint8)
                    size = (w, h)
                t_frame = time.time()
                buf[:] = 0
                self._paint(buf, snap)
                ctypes.memmove(bits, buf.ctypes.data, buf.nbytes)
                dst = wt.POINT(x, y)
                srcp = wt.POINT(0, 0)
                sz = wt.SIZE(w, h)
                blend = _BLEND(0, 0, 255, 1)   # AC_SRC_OVER + AC_SRC_ALPHA
                ok = user32.UpdateLayeredWindow(hwnd, scr, ctypes.byref(dst),
                                                ctypes.byref(sz), mdc,
                                                ctypes.byref(srcp), 0,
                                                ctypes.byref(blend), 2)
                if not shown:
                    user32.ShowWindow(hwnd, 4)  # SW_SHOWNOACTIVATE
                    shown = True
                    DIAG.log("overlay shown at %s,%s %sx%s ok=%s" % (x, y, w, h, ok))
                dt = time.time() - t_frame
                if dt > 0.2:
                    DIAG.log("overlay slow frame %.0fms %sx%s" % (dt * 1000, w, h))
                time.sleep(0.033)
        except Exception:
            DIAG.log("overlay thread died:", traceback.format_exc())
        finally:
            if bmp is not None:
                gdi32.SelectObject(mdc, old)
                gdi32.DeleteObject(bmp)
            gdi32.DeleteDC(mdc)
            user32.ReleaseDC(None, scr)
            user32.DestroyWindow(hwnd)

    def _paint(self, buf, s):
        pts = s.get("route")
        if pts is not None and len(pts) >= 3:
            arr = np.array([[int(a), int(b)] for a, b in pts], np.int32)
            cv2.polylines(buf, [arr], False, (77, 77, 255, 255), 1, cv2.LINE_AA)
        if pts is not None and len(pts):
            step = max(1, len(pts) // 200)
            for px, py in pts[::step]:
                cv2.rectangle(buf, (int(px), int(py)),
                              (int(px) + 2, int(py) + 2), (77, 77, 255, 255), -1)
        dot = s.get("dot")
        tip = s.get("tip")
        if dot:
            p = (int(dot[0]), int(dot[1]))
            cv2.circle(buf, p, 4, (255, 255, 255, 255), 1)
            if tip:
                cv2.arrowedLine(buf, p, (int(tip[0]), int(tip[1])),
                                (110, 255, 61, 255), 2, tipLength=0.25)
        tg = s.get("target")
        if tg:
            cv2.circle(buf, (int(tg[0]), int(tg[1])), 6,
                       (0, 212, 255, 255), 1)
        e = s.get("err")
        src = s.get("src")
        tag = "BLUE" if src == "蓝线" else ("YELLOW" if src == "黄线" else "--")
        txt = "%s  B%d Y%d  %s  %.0ffps" % (
            tag, s.get("n_blue", 0), s.get("n_yellow", 0),
            ("%+.1fdeg" % e) if e is not None else "no-err",
            s.get("fps", 0.0))
        cv2.putText(buf, txt, (8, buf.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (255, 247, 124, 255), 1, cv2.LINE_AA)


# ---------------- Material You 界面 ----------------
BG = "#F3EDF7"
CARD = "#ECE6F0"
PRIMARY = "#6750A4"
PRIMARY_DARK = "#56428F"
ON_PRIMARY = "#FFFFFF"
TONAL = "#E8DEF8"
ON_TONAL = "#1D192B"
ON_SURFACE = "#1D1B20"
ON_VAR = "#49454F"
OUTLINE = "#79747E"
ERR = "#B3261E"
GOOD = "#2E7D32"
OFF_BG = "#E7E0EC"
OFF_FG = "#A9A3B0"
FONT = "Microsoft YaHei UI"


def rr(cv, x0, y0, x1, y1, r, fill, outline="", width=1, tag=""):
    pts = []
    for cx, cy, a0, a1 in ((x1 - r, y0 + r, -90, 0), (x1 - r, y1 - r, 0, 90),
                           (x0 + r, y1 - r, 90, 180), (x0 + r, y0 + r, 180, 270)):
        for i in range(7):
            a = math.radians(a0 + (a1 - a0) * i / 6.0)
            pts += [cx + r * math.cos(a), cy + r * math.sin(a)]
    return cv.create_polygon(pts, fill=fill, outline=outline, width=width,
                             smooth=False, tags=tag)


class Pill:
    def __init__(self, cv, box, text, kind, cmd):
        self.cv, self.box, self.kind, self.cmd = cv, box, kind, cmd
        self.text = text
        self.enabled = True
        self.hover = False
        self.tag = f"p{id(self)}"
        self._poly = None
        self._txt = None
        cv.tag_bind(self.tag, "<Enter>", lambda e: self._hov(True))
        cv.tag_bind(self.tag, "<Leave>", lambda e: self._hov(False))
        cv.tag_bind(self.tag, "<Button-1>", lambda e: self.cmd()
                    if self.enabled else None)
        self.draw()

    def _colors(self):
        if not self.enabled:
            return OFF_BG, OFF_FG
        if self.kind == "filled":
            return (PRIMARY_DARK if self.hover else PRIMARY), ON_PRIMARY
        return ("#DCD1EE" if self.hover else TONAL), ON_TONAL

    def _hov(self, v):
        # 只改颜色, 不删除重建: 删除重建会让鼠标下的图元反复触发 Enter/Leave 死循环
        if self.hover == v:
            return
        self.hover = v
        bg, fg = self._colors()
        try:
            self.cv.itemconfigure(self._poly, fill=bg)
            self.cv.itemconfigure(self._txt, fill=fg)
        except Exception:
            pass

    def set(self, text=None, enabled=None, kind=None):
        if text is not None:
            self.text = text
        if enabled is not None:
            self.enabled = enabled
        if kind is not None:
            self.kind = kind
        self.draw()

    def draw(self):
        cv = self.cv
        cv.delete(self.tag)
        x0, y0, x1, y1 = self.box
        bg, fg = self._colors()
        self._poly = rr(cv, x0, y0, x1, y1, (y1 - y0) // 2, bg, tag=self.tag)
        self._txt = cv.create_text((x0 + x1) / 2, (y0 + y1) / 2, text=self.text,
                                   fill=fg, font=(FONT, 12, "bold"), tags=self.tag)


class Toggle:
    """一行开关: 左标题 右滑块"""

    def __init__(self, cv, y, label, value, cb):
        self.cv, self.label, self.value, self.cb = cv, label, value, cb
        self.tag = f"t{id(self)}"
        self.x0, self.y0, self.x1, self.y1 = 20, y, 400, y + 38
        cv.tag_bind(self.tag, "<Button-1>", lambda e: self.flip())
        self.draw()

    def flip(self):
        self.value = not self.value
        self.draw()
        self.cb(self.value)

    def draw(self):
        cv = self.cv
        cv.delete(self.tag)
        rr(cv, self.x0, self.y0, self.x1, self.y1, 19, "#F7F2FA", tag=self.tag)
        cv.create_text(38, (self.y0 + self.y1) / 2, text=self.label, anchor="w",
                       fill=ON_SURFACE, font=(FONT, 10), tags=self.tag)
        tx0, tx1 = 340, 384
        ty0, ty1 = self.y0 + 10, self.y1 - 10
        bg = PRIMARY if self.value else "#CAC4D0"
        rr(cv, tx0, ty0, tx1, ty1, 9, bg, tag=self.tag)
        kx = tx1 - 9 if self.value else tx0 + 9
        cv.create_oval(kx - 7, (ty0 + ty1) / 2 - 7, kx + 7,
                       (ty0 + ty1) / 2 + 7, fill="#FFFFFF", outline="",
                       tags=self.tag)


class App:
    def __init__(self, root):
        self.root = root
        root.title("LCC 小地图循迹")
        root.configure(bg=BG)
        root.geometry("420x510+100+100")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.cv = tk.Canvas(root, bg=BG, highlightthickness=0, bd=0,
                            width=420, height=510)
        self.cv.pack(fill="both", expand=True)

        self.opts = {"parallel": False, "tol": False, "overlay": True}
        self.lcc = None
        self.ov = Overlay()
        self._start_req = None    # [kind, done, hwnd] 找窗口放到后台线程, 不卡界面
        self._tick_n = 0
        self._build()
        root.after(150, self.tick)

    def _build(self):
        cv = self.cv
        cv.create_text(24, 26, text="LCC 小地图循迹", anchor="w",
                       fill=ON_SURFACE, font=(FONT, 17, "bold"))
        cv.create_text(24, 52, text="只识别左上角小地图 · 只控 A / D",
                       anchor="w", fill=ON_VAR, font=(FONT, 9))

        rr(cv, 20, 72, 400, 196, 26, CARD)
        self.dot = cv.create_oval(38, 96, 50, 108, fill=OUTLINE, outline="")
        self.t_state = cv.create_text(62, 102, text="就绪", anchor="w",
                                      fill=ON_SURFACE, font=(FONT, 13, "bold"))
        self.t_sub = cv.create_text(38, 128, text="", anchor="nw", fill=ON_VAR,
                                    font=(FONT, 9), width=344)

        self.b_run = Pill(cv, (20, 212, 400, 264), "开始循迹", "filled",
                          self.toggle_run)
        self.tg_par = Toggle(cv, 276, "平行行驶（只对齐方向, 不拉回车道）",
                             False, lambda v: self.opts.update(parallel=v))
        self.tg_tol = Toggle(cv, 320, "识别放宽（每通道允许 ±1 色差）", False,
                             lambda v: self.opts.update(tol=v))
        self.tg_ov = Toggle(cv, 364, "叠加层（把识别结果画在游戏上）", True,
                            self._toggle_overlay)

        cv.create_text(210, 438, text="油门刹车永远归你 · 你按 A/D 时自动让出",
                       fill=OUTLINE, font=(FONT, 8))
        self.b_snap = Pill(cv, (20, 452, 400, 492), "保存小地图截图（校准用）",
                           "tonal", self.snap)

    # ---------- 状态 ----------
    def _state(self, title, sub, color):
        self.cv.itemconfigure(self.t_state, text=title)
        self.cv.itemconfigure(self.dot, fill=color)
        self.cv.itemconfigure(self.t_sub, text=sub)

    def _toggle_overlay(self, v):
        self.opts["overlay"] = v
        if not v:
            self.ov.hide()

    def snap(self):
        """把当前小地图区域存成 PNG, 用于校准识别色号"""
        hwnd = find_game_window()
        if not hwnd:
            self._state("没找到游戏窗口", "先开游戏再点", ERR)
            return
        g = Grab()
        try:
            roi, _bb = g.roi(hwnd, 0.25, 0.45)
        finally:
            g.close()
        p = os.path.join(os.path.expanduser("~"), "Desktop",
                         time.strftime("小地图_%Y%m%d_%H%M%S.png"))
        try:
            cv2.imwrite(p, roi)
            DIAG.log("snap saved %s" % p)
            self._state("小地图已保存", p, GOOD)
        except Exception as e:
            self._state("保存失败", str(e), ERR)

    # ---------- 循迹 ----------
    def toggle_run(self):
        DIAG.log("toggle_run 点击, lcc=%s" % (self.lcc is not None))
        if self.lcc is not None:
            self._stop_run()
            return
        if self._start_req is not None:
            self._start_req[2] = 0          # 再点一次 = 取消等待
            return
        self._start_req = ["run", False, 0]
        self.b_run.set("正在查找窗口…", enabled=False, kind="tonal")
        req = self._start_req

        def work():
            t = time.time()
            h = find_game_window()
            DIAG.log("find_game_window=%s 耗时 %.0fms" % (
                h, (time.time() - t) * 1000))
            req[2] = h or 0
            req[1] = True

        threading.Thread(target=work, daemon=True).start()

    def _stop_run(self):
        if self._start_req is not None:
            self._start_req[2] = 0
            self._start_req = None
        if self.lcc is not None:
            self.lcc.stop()          # 不 join: 线程 33ms 内自行退出, 不阻塞界面
            self.lcc = None
        release_steer()
        self.b_run.set("开始循迹", kind="filled")
        self.ov.hide()
        self._state("已停止", "A/D 已松开", GOOD)

    # ---------- 主循环 ----------
    def tick(self):
        _HB[0] = time.time()
        self._tick_n += 1
        t_tick = time.time()
        req = self._start_req
        if req is not None and req[1]:
            self._start_req = None
            kind, _, hwnd = req
            self.b_run.set(enabled=True)
            if hwnd:
                self.lcc = LCC(self.opts)
                self.lcc.start()
                self.b_run.set("结束循迹", kind="tonal")
                self._state("● 循迹中", "只按 A/D, 切出游戏立刻松手", PRIMARY)
            else:
                self.b_run.set("开始循迹", kind="filled")
                self._state("没找到游戏窗口", "把异环切到前台再点一次", ERR)
        if self.lcc is not None:
            t = self.lcc.tele
            if self.lcc.err:
                msg = self.lcc.err
                self._stop_run()
                self._state("循迹中断", msg, ERR)
            elif t.get("manual"):
                self._state("手动接管", "你按着 A/D, 自动转向已暂停", PRIMARY_DARK)
                if self.opts["overlay"]:
                    bb = t.get("bb")
                    if bb and bb[2] > 0:
                        snap = {k: t.get(k) for k in (
                            "route", "dot", "tip", "target", "err", "src",
                            "n_blue", "n_yellow", "fps")}
                        self.ov.show(bb[0], bb[1], bb[2], bb[3], snap)
                else:
                    self.ov.hide()
            else:
                e = t.get("err")
                head = t.get("head")
                self._state(
                    "● 循迹中",
                    f"路线 {t['src']} · 蓝 {t['n_blue']} · 黄 {t['n_yellow']} · "
                    f"{t['fps']:.0f}fps\n"
                    f"箭头 {('%.1f°' % head) if head is not None else '--'} · "
                    f"偏差 {('%.1f°' % e) if e is not None else '--'}"
                    f"{'  (不在游戏窗口)' if not self.lcc._fg else ''}",
                    PRIMARY)
                if self.opts["overlay"]:
                    bb = t.get("bb")
                    if bb and bb[2] > 0:
                        snap = {k: t.get(k) for k in (
                            "route", "dot", "tip", "target", "err", "src",
                            "n_blue", "n_yellow", "fps")}
                        self.ov.show(bb[0], bb[1], bb[2], bb[3], snap)
                else:
                    self.ov.hide()
        dt = time.time() - t_tick
        if dt > 0.2:
            DIAG.log("tick 慢 %.0fms" % (dt * 1000))
        _HB[0] = time.time()
        self.root.after(60, self.tick)

    def close(self):
        try:
            if self.lcc is not None:
                self._stop_run()
        finally:
            self.ov.close()
            release_all()
            self.root.destroy()


def main():
    # pythonw 下 stdout/stderr 可能是管道, 写满会把主线程卡死: 统一改写到日志文件
    try:
        os.makedirs(os.path.dirname(DIAG_PATH), exist_ok=True)
        logf = open(os.path.join(os.path.dirname(DIAG_PATH), "app.log"),
                    "a", encoding="utf-8", buffering=1)
        sys.stdout = sys.stderr = logf
    except Exception:
        pass
    start_watchdog()
    DIAG.log("app 启动 pid=%s python=%s" % (os.getpid(), sys.version.split()[0]))
    root = tk.Tk()

    def _tk_exc(exc, val, tb):
        DIAG.log("Tk 回调异常:\n" + "".join(traceback.format_exception(exc, val, tb)))

    root.report_callback_exception = _tk_exc
    try:
        hwnd = user32.GetParent(root.winfo_id())
        v = ctypes.c_int(2)
        ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, 33,
                                                   ctypes.byref(v), 4)
        zero = ctypes.c_int(0)
        ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, 20,
                                                   ctypes.byref(zero), 4)
    except Exception:
        pass
    App(root)
    DIAG.log("界面就绪, 进入 mainloop")
    root.mainloop()
    DIAG.log("mainloop 退出")


if __name__ == "__main__":
    main()
