#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""纯 OpenCV 能量机关识别器 —— v5 尺度自适应重写，零 ROS 依赖。

【为什么要重写】
旧版(v1~v4)靠一堆写死的绝对参数认灯条：BLOB_AREA_MAX=180、ARM_LEN=42、
CLUSTER_R=1.6……结果只在一个特定相机/距离下能工作：
  - 近景机载相机：灯条约 260px > 180，被全滤掉 -> 0 个靶；
  - 远景固定相机：灯条约 85px，能检出但漏掉暗一些的靶。
同一套代码换个距离就崩。这就是反复"识别不准"的根本原因，调状态阈值治标不治本。

【v5 核心思路：用形状，不用绝对尺寸】
真灯条在任意距离下都是"近似圆/方块"：圆形度 circ≈0.65~0.76、填充率 fill≈0.5~0.63、
长宽比 AR≈1.1~1.5。而场地蓝线是细长条(circ<0.36、AR 大)或大片区域(面积极大)。
这些是尺度无关的比值。于是：
  1) 颜色掩码找蓝色/青色 -> 连通域；
  2) 用形状(circ/fill/AR)+相对面积筛出灯条，不依赖写死像素面积；
  3) 灯条按"自适应半径(灯条尺寸中位数×倍数)"聚类成靶盘；
  4) 数一个靶盘的灯条数定状态：>=3 待激活，2 已激活（验对称滤假靶）。

对外接口保持不变：detect()/draw_boxes()/Plate.center/arm_cx/state/blue_ratio，
mission_viewer.py 等调用方无需修改。
"""
import math
import os
from typing import List, Optional, Tuple

import cv2
import numpy as np


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class Plate:
    def __init__(self):
        self.center: Optional[Tuple[float, float]] = None
        self.arms = {"U": None, "D": None, "L": None, "R": None}
        self.arm_cx: dict = {}          # 兼容旧接口：各方向灯条中心（画框用）
        self.blue_ratio: dict = {}      # 兼容旧接口：四象限亮度比（诊断用）
        self.state: int = 0
        self.area: float = 0.0
        self.lamp_count: int = 0        # 新增：检出的灯条数（状态判定依据）

    @property
    def lit_count(self) -> int:
        return sum(1 for k in ("U", "D", "L", "R") if self.arms[k] is not None)


class RuneDetector:
    # ---- 颜色掩码 ----
    BLUE = (85, 110, 90, 105)   # h_lo, s_min, v_min, h_hi（放宽覆盖青蓝）
    TEAM = "blue"

    # ---- 灯条形状判据（尺度无关）----
    LAMP_AR_MAX = 2.0           # 长宽比上限：真灯条近方形；场地细线 AR 大
    LAMP_CIRC_MIN = 0.40        # 圆形度下限：真灯条 0.65~0.76；场地线 <0.36
    LAMP_FILL_MIN = 0.25        # 填充率下限：滤掉空心/细碎噪声
    LAMP_FILL_MAX = 0.98

    # ---- 聚类 ----
    CLUSTER_SCALE = 4.0         # 聚类半径 = 灯条尺寸中位数 × 此值
    CLUSTER_MIN_R = 30.0
    CLUSTER_SIZE_MIN = 0.4      # 同组灯条尺寸比下限
    CLUSTER_SIZE_MAX = 2.5

    # ---- 状态判定 ----
    STATE_MIN_LAMPS = 3         # >=3 条灯 -> 待激活（用户规则）
    STATE_LR_SYM = 0.55         # 2 条灯时左右对称度下限（滤场地蓝线假靶）
    STATE_ABS_MIN = 0.03

    def __init__(self, team="blue", scale=1.0, far=False):
        self.TEAM = team
        self.far = far          # 兼容旧接口；v5 尺度自适应，far 不再改面积阈值
        # 环境变量可调（无需改代码）：
        #   RUNE_LAMP_AR_MAX / RUNE_LAMP_CIRC_MIN  灯条形状阈值
        #   RUNE_CLUSTER_SCALE                     聚类半径倍数
        #   RUNE_STATE_LR_SYM                      2灯对称度阈值
        #   RUNE_STATE_CONFIRM                     帧间状态确认帧数(默认1=即时)
        #   RUNE_SCREEN=0                          状态退回旧的固定阈值判据(A/B)
        self.LAMP_AR_MAX = float(os.environ.get("RUNE_LAMP_AR_MAX", str(self.LAMP_AR_MAX)))
        self.LAMP_CIRC_MIN = float(os.environ.get("RUNE_LAMP_CIRC_MIN", str(self.LAMP_CIRC_MIN)))
        self.CLUSTER_SCALE = float(os.environ.get("RUNE_CLUSTER_SCALE", str(self.CLUSTER_SCALE)))
        self.STATE_LR_SYM = float(os.environ.get("RUNE_STATE_LR_SYM", str(self.STATE_LR_SYM)))
        self.SCREEN = os.environ.get("RUNE_SCREEN", "1") != "0"
        self.STATE_CONFIRM = int(os.environ.get("RUNE_STATE_CONFIRM", "1"))
        # ---- 已激活锁存 + 迟滞（解决"间隙期已激活被误判为待激活"）----
        # 靶一旦判为已激活(2)就锁存；此后即使某些帧因灯条切换过渡态被判成
        # 待激活(1)，也不会立即翻色——必须连续 LATCH_FLIP_FRAMES 帧都出现
        # 待激活证据才允许翻转。这符合规则：靶激活后永不回退（阶段重置除外）。
        self.LATCH_ENABLE = os.environ.get("RUNE_ACTIVE_LATCH", "1") != "0"
        self.LATCH_FLIP_FRAMES = int(os.environ.get("RUNE_LATCH_FLIP_FRAMES", "12"))
        self.LATCH_EXPIRE = int(os.environ.get("RUNE_LATCH_EXPIRE", "60"))  # 约2s@30fps 未见则清
        self.AUTH_MATCH_RATIO = float(os.environ.get("RUNE_AUTH_MATCH_RATIO", "0.08"))
        self._latch = {}           # grid_key -> {"flip":连续待激活帧数, "seen":最近帧号}
        self._frame_no = 0
        self._auth = None          # 权威状态注入：(states, pixel_positions)
        self._hist = []            # 目标存在历史（框稳定）
        self._state_hist = {}      # 按位置 -> 最近若干帧 state

    # ---------- 颜色掩码 ----------
    def _color_mask(self, hsv):
        s_min, v_min = self.BLUE[1], self.BLUE[2]
        if self.TEAM == "red":
            m1 = cv2.inRange(hsv, (0, s_min, v_min), (12, 255, 255))
            m2 = cv2.inRange(hsv, (165, s_min, v_min), (179, 255, 255))
            mask = cv2.bitwise_or(m1, m2)
        else:
            mask = cv2.inRange(hsv, (int(self.BLUE[0]), s_min, v_min),
                               (int(self.BLUE[3]), 255, 255))
        k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
        return mask

    # ---------- 找灯条（形状筛选，尺度无关）----------
    def _find_lamps(self, mask, img_wh):
        h, w = img_wh
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        amin = max(18.0, w * h / 16000.0)   # 相对面积下限（约55px@1280x720）
        amax = w * h / 8.0                  # 相对面积上限（滤场地大片蓝色）
        lamps = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a < amin or a > amax:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            peri = cv2.arcLength(c, True)
            circ = 4 * np.pi * a / (peri * peri) if peri > 0 else 0.0
            fill = a / (bw * bh) if bw * bh > 0 else 0.0
            ar = max(bw, bh) / max(min(bw, bh), 1)
            if ar > self.LAMP_AR_MAX or circ < self.LAMP_CIRC_MIN:
                continue
            if fill < self.LAMP_FILL_MIN or fill > self.LAMP_FILL_MAX:
                continue
            M = cv2.moments(c)
            if M["m00"] <= 1e-6:
                continue
            cx, cy = M["m10"] / M["m00"], M["m01"] / M["m00"]
            lamps.append({
                "center": (float(cx), float(cy)), "area": float(a),
                "size": math.sqrt(bw * bh), "circ": circ, "fill": fill, "ar": ar,
                "rect": (x, y, bw, bh),
            })
        return lamps

    # ---------- 聚类成靶盘 ----------
    def _cluster_plates(self, lamps, img_wh):
        if not lamps:
            return []
        sizes = sorted(l["size"] for l in lamps)
        med = sizes[len(sizes) // 2]
        R = max(med * self.CLUSTER_SCALE, self.CLUSTER_MIN_R)
        used = [False] * len(lamps)
        groups = []
        order = sorted(range(len(lamps)), key=lambda i: lamps[i]["area"], reverse=True)
        for i in order:
            if used[i]:
                continue
            used[i] = True
            grp = [i]
            seed = lamps[i]
            for j in order:
                if used[j]:
                    continue
                d = math.hypot(lamps[j]["center"][0] - seed["center"][0],
                               lamps[j]["center"][1] - seed["center"][1])
                scale = lamps[j]["size"] / max(seed["size"], 1e-6)
                if d <= R and self.CLUSTER_SIZE_MIN <= scale <= self.CLUSTER_SIZE_MAX:
                    grp.append(j)
                    used[j] = True
            if len(grp) >= 2:
                groups.append(grp)

        plates = []
        for grp in groups:
            cx = sum(lamps[g]["center"][0] for g in grp) / len(grp)
            cy = sum(lamps[g]["center"][1] for g in grp) / len(grp)
            plate = Plate()
            plate.center = (cx, cy)
            plate.area = sum(lamps[g]["area"] for g in grp)
            plate.lamp_count = len(grp)
            # 填 arm_cx：按灯条相对中心的方向归入 U/D/L/R（兼容画框）
            arm_raw = {}
            for g in grp:
                lx, ly = lamps[g]["center"]
                dx, dy = lx - cx, ly - cy
                if abs(dx) >= abs(dy):
                    key = "R" if dx > 0 else "L"
                else:
                    key = "D" if dy > 0 else "U"
                old = arm_raw.get(key)
                if old is None or lamps[g]["area"] > old[2]:
                    arm_raw[key] = (lx, ly, lamps[g]["area"])
            plate.arm_cx = {k: (v[0], v[1]) for k, v in arm_raw.items()}
            plate.arms = {k: (plate.arm_cx[k] if k in plate.arm_cx else None)
                          for k in ("U", "D", "L", "R")}
            plate.blue_ratio = self._quadrant_ratio_from_lamps(lamps, grp, (cx, cy))
            plate.state = self._classify_state(plate.blue_ratio, len(grp), plate.arm_cx)
            plates.append(plate)

        # 去重：中心过近的只留灯条数多的
        plates.sort(key=lambda p: -p.lamp_count)
        final = []
        for p in plates:
            if any(math.hypot(p.center[0] - f.center[0], p.center[1] - f.center[1]) < R * 0.7
                   for f in final):
                continue
            final.append(p)
        w, h = img_wh
        final.sort(key=lambda p: math.hypot(p.center[0] - w / 2.0, p.center[1] - h / 2.0))
        return final

    def _quadrant_ratio_from_lamps(self, lamps, grp, center):
        """兼容旧接口：按灯条到中心的方向统计相对亮度（诊断用，不参与状态判定）。"""
        cx, cy = center
        acc = {"U": 0.0, "D": 0.0, "L": 0.0, "R": 0.0}
        ref = max(lamps[g]["area"] for g in grp)
        for g in grp:
            lx, ly = lamps[g]["center"]
            dx, dy = lx - cx, ly - cy
            if abs(dx) >= abs(dy):
                key = "R" if dx > 0 else "L"
            else:
                key = "D" if dy > 0 else "U"
            acc[key] = max(acc[key], lamps[g]["area"] / max(ref, 1e-6))
        return acc

    # ---------- 状态判定 ----------
    def _classify_state(self, ratios, lamp_count=None, arm_cx=None):
        """数灯条定状态：>=3 待激活(1)，2 已激活(2)，其余无效(-1)。"""
        n = lamp_count if lamp_count is not None else sum(1 for v in ratios.values() if v > 0)
        if not self.SCREEN:
            # 旧判据（A/B 对比用）：固定阈值数象限
            vals = [float(ratios.get(k, 0.0)) for k in ("U", "D", "L", "R")]
            th = 0.05
            hit = sum(1 for v in vals if v > th)
            if hit >= 3:
                return 1
            if hit == 2 and vals[2] > th and vals[3] > th:
                return 2
            return -1
        if n >= self.STATE_MIN_LAMPS:
            return 1                          # >=3 条灯 -> 待激活（用户规则）
        if n == 2:
            # 2 条灯 -> 已激活；验左右对称滤掉场地蓝线凑的假靶
            cx_keys = set((arm_cx or {}).keys())
            if {"L", "R"}.issubset(cx_keys):
                L = float(ratios.get("L", 0.0))
                R = float(ratios.get("R", 0.0))
                if L > self.STATE_ABS_MIN and R > self.STATE_ABS_MIN:
                    sym = min(L, R) / max(L, R, 1e-6)
                    if sym < self.STATE_LR_SYM:
                        return -1
            return 2
        return -1                             # 不足 2 条灯 -> 无效

    def _confirm_state(self, center, raw_state, w, h, grid=0.04):
        """帧间状态确认：默认 STATE_CONFIRM=1 = 即时反映当前帧。"""
        diag = max(1.0, math.hypot(w, h))
        key = (round((center[0] / diag) / grid), round((center[1] / diag) / grid))
        hist = self._state_hist.setdefault(key, [])
        hist.append(raw_state)
        n = self.STATE_CONFIRM
        if len(hist) > max(n, 4):
            del hist[:len(hist) - max(n, 4)]
        if len(hist) >= n and len(set(hist[-n:])) == 1:
            return hist[-1]
        for st in reversed(hist[:-1]):
            if st >= 0 and hist.count(st) >= n:
                return st
        return raw_state

    def _grid_key(self, center, w, h, grid=0.04):
        diag = max(1.0, math.hypot(w, h))
        return (round((center[0] / diag) / grid), round((center[1] / diag) / grid))

    # ---- 权威状态注入 + 已激活锁存（间隙期防误判）----
    def set_authoritative(self, states, positions, img_wh):
        """由可视化窗口注入 driver 的真实灯态/靶屏幕坐标。

        states: 5 个靶的 0/1/2；positions: 对应的 (x,y) 像素。
        视觉检测只负责"在哪"，最终颜色以权威为准；这样即便灯条切换过渡帧
        被数错，也不会出现"已激活却显示待激活"。
        """
        try:
            if states is None or positions is None:
                self._auth = None
                return
            st = [int(x) for x in states]
            px = [(float(p[0]), float(p[1])) for p in positions]
            self._auth = (st, px, tuple(img_wh))
        except (ValueError, TypeError, IndexError):
            self._auth = None

    def reset_latches(self):
        """阶段切换时清空锁存（fixed/random_fixed 靶位置会复用）。"""
        self._latch.clear()
        self._state_hist.clear()

    def _latched_state(self, center, raw_state, w, h):
        """锁存版状态：已激活(2)粘滞，待激活(1)需连续多帧才翻转。"""
        if not self.LATCH_ENABLE:
            return raw_state
        key = self._grid_key(center, w, h)
        e = self._latch.get(key)
        if e is None:
            if raw_state == 2:
                self._latch[key] = {"flip": 0, "seen": self._frame_no}
            return raw_state
        # 位置长期未出现 -> 视为靶已重置/移走，清掉锁存
        if self._frame_no - e["seen"] > self.LATCH_EXPIRE:
            self._latch.pop(key, None)
            if raw_state == 2:
                self._latch[key] = {"flip": 0, "seen": self._frame_no}
            return raw_state
        e["seen"] = self._frame_no
        if raw_state == 2:
            e["flip"] = 0
            return 2
        if raw_state == 1:
            e["flip"] += 1
            if e["flip"] >= self.LATCH_FLIP_FRAMES:
                # 连续多帧确认真变成待激活（阶段重置后的新目标），放行
                self._latch.pop(key, None)
                return 1
            # 过渡帧：维持已激活
            return 2
        # raw_state <0：本帧没稳定判出，保持已激活锁存，避免闪烁
        return 2

    def _authoritative_state(self, center, w, h):
        """用权威 state 覆盖（按最近屏幕距离匹配，超阈值则不改）。返回 None 表示不改。"""
        if not self._auth:
            return None
        states, positions, (aw, ah) = self._auth
        if aw != w or ah != h or not positions:
            return None
        cx, cy = center
        best_i, best_d = -1, 1e18
        for i, (px, py) in enumerate(positions):
            if i >= len(states):
                break
            d = math.hypot(cx - px, cy - py)
            if d < best_d:
                best_d, best_i = d, i
        if best_i < 0:
            return None
        tol = max(24.0, math.hypot(w, h) * self.AUTH_MATCH_RATIO)
        if best_d > tol:
            return None
        s = int(states[best_i])
        return s if s in (0, 1, 2) else None

    def _quadrant_ratio(self, mask, c, arm_px=None, hsv=None):
        """兼容旧接口：保留空实现（v5 不参与判定）。"""
        return {"U": 0.0, "D": 0.0, "L": 0.0, "R": 0.0}

    # ---------- 主入口 ----------
    def detect(self, bgr):
        """返回 (draw_plates, best, mask)。"""
        h, w = bgr.shape[:2]
        self._frame_no += 1
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = self._color_mask(hsv)
        lamps = self._find_lamps(mask, (w, h))
        plates = self._cluster_plates(lamps, (w, h))
        for p in plates:
            p.state = self._confirm_state(p.center, p.state, w, h)
            # 已激活锁存：间隙过渡帧不把已激活翻成待激活
            p.state = self._latched_state(p.center, p.state, w, h)
            # 权威裁决：driver 推来的真实灯态优先级最高
            auth_s = self._authoritative_state(p.center, w, h)
            if auth_s is not None:
                p.state = auth_s
                if auth_s == 2:
                    self._latched_state(p.center, 2, w, h)  # 同步刷新锁存
        plates = [p for p in plates if p.state >= 0]

        # 帧间存在稳定：state>=1 立即画；其余连续出现 3 帧才画
        diag = max(1.0, math.hypot(w, h))
        cur = [(float(p.center[0]) / diag, float(p.center[1]) / diag) for p in plates]
        self._hist.append(cur)
        if len(self._hist) > 4:
            self._hist.pop(0)
        cnt = {}
        for fr in self._hist:
            for nx, ny in fr:
                k = (round(nx / 0.04), round(ny / 0.04))
                cnt[k] = cnt.get(k, 0) + 1
        draw = []
        for p in plates:
            k = (round((p.center[0] / diag) / 0.04), round((p.center[1] / diag) / 0.04))
            if p.state >= 1 or cnt.get(k, 0) >= 3:
                draw.append(p)

        cand = [p for p in plates if p.state == 1]
        best = min(cand, key=lambda p: math.hypot(p.center[0] - w / 2.0,
                                                 p.center[1] - h / 2.0)) if cand else None
        return draw, best, mask

    def draw_boxes(self, img, plates, best):
        """在原图上画识别框（原地修改 img）。"""
        color_map = {0: (128, 128, 128), 1: (255, 255, 0), 2: (0, 200, 255)}
        name_map = {0: "UNSELECTED", 1: "TO_ACTIVATE", 2: "ACTIVATED"}
        for p in plates:
            if p.center is None:
                continue
            c = (int(p.center[0]), int(p.center[1]))
            col = color_map.get(p.state, (128, 128, 128))
            r = 24
            cv2.circle(img, c, r, col, 2)
            for pt in p.arm_cx.values():
                cv2.rectangle(img, (int(pt[0]) - 5, int(pt[1]) - 5),
                              (int(pt[0]) + 5, int(pt[1]) + 5), col, -1)
            cv2.putText(img, name_map.get(p.state, "?"),
                        (c[0] - r, c[1] - r - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
        if best is not None and best.center is not None:
            c = (int(best.center[0]), int(best.center[1]))
            cv2.drawMarker(img, c, (0, 255, 255), cv2.MARKER_CROSS, 40, 2)
        return img
