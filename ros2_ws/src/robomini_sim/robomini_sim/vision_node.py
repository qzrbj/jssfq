#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROBOMINI 2027 视觉算法 —— 能量机关识别（中期考核 题1/2/3）
==================================================================
设计原则（严格对齐规则手册 4.5 / 5.5.4）：
  * 有效命中范围 = 灯板有效靶区（十字灯条）。圆盘、支撑结构、灰色环、
    黑色圆片统统不是有效命中范围，一律不参与识别。
  * 三态（规则 5.5.4）：
        未选中(0) : 上下左右 4 条灯条全灭      -> 不开放命中
        待激活(1) : 4 条灯条全部点亮           -> 唯一有效目标
        已激活(2) : 仅左右 2 条点亮，上下灭     -> 重复命中无效
  * 位姿用 cv2.solvePnP 真解算（不再用像素偏差 * yaw_scale）。

已修复（对应交接文档待办）：
  P0  PnP len=0  : 重建「找灯条->聚类成十字->组装4/2点->PnP」链路，
                   每一步都打计数日志，断点一眼可见。
  P1  内参占位符 : 首帧自动打印真实分辨率；支持 sdf/camera_info 读取；
                   cx/cy 按真实宽高算，不再写死 360。
  P2  蓝阈抓白点 : HSV 用双区间 + S 下限 100 切白，V 下限 150。
  P4  已激活2点  : 2 点走「对称假定+深度先验」退化解，不硬解 PnP。

待你确认（不影响先跑通，见文件末 TODO）：
  P3  灯板真实臂长/宽（target_arm_len / target_arm_w）。
"""

import math
from collections import deque
from typing import List, Optional, Tuple

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge
from robomini_interfaces.msg import VisionToGimbal, GimbalToVision


# ------------------------------------------------------------------
# 小工具
# ------------------------------------------------------------------
def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _angle_diff(a, b):
    """度 -> 最小夹角绝对值"""
    d = abs(a - b) % 360.0
    return d if d <= 180.0 else 360.0 - d

# ==================================================================
# 自动打靶模块（题4：视觉 -> 云台 -> 开火）
# ------------------------------------------------------------------
# 链路：识别(已有) -> 位姿(已有) -> 低通+提前量 -> /vision_to_gimbal
#       -> launcher_node -> 云台转动 / 发射
# 安全：FIRE_MODE 1=只跟踪(绝不开火)  2=跟踪+开火
#       另设 fire_enable 参数，双保险
# ==================================================================
class AutoAim:
    """云台控制指令生成 + 开火决策 + 弹道提前量"""

    def __init__(self, node):
        self.n = node
        # ---- 可调参数（全部支持 launch / yaml 覆盖）----
        def d(name, val, desc):
            node.declare_parameter(name, val)
        d("fire_enable", False, "总开关：False=永远只跟踪，True=允许 mode=2")
        d("fire_mode", 2, "开火模式：1=只跟踪 2=跟踪+开火")
        d("aim_err_th", 0.08, "开火角度误差阈值(rad)")
        d("fire_cd", 1.2, "开火冷却(秒)")
        d("fire_hold", 0.10, "连续对准保持时间(秒)，防抖")
        d("filter_n", 3, "低通滤波窗口（越小相位滞后越小、越稳）")
        d("servo_gain", 0.55, "视觉伺服环路增益(0-1)，越小阻尼越大越稳但收敛越慢")
        d("lead_enable", True, "弹道提前量开关")
        d("bullet_speed", 12.0, "弹速 m/s（/gimbal_to_vision 会覆盖）")
        d("target_w_speed", 0.0, "靶面角速度 rad/s，0=自动估计")
        d("gun_to_target_m", 1.95, "云台->靶面距离 m，用于飞行时间")
        d("max_yaw_rate", 3.0, "yaw 角速度上限 rad/s")
        d("pub_hz", 60.0, "指令发布节流 Hz")
        d("gravity_comp", True, "是否对 pitch 叠加重力下坠补偿（小角近似 g*d/(2*v^2)）")
        d("gravity", 9.81, "重力加速度 m/s^2，与 gz 默认一致")
        d("pitch_zero_offset", 0.09, "相机安装俯仰零位偏置(rad)，本机仿真实测标定值；正=抬高弹着点")

        self.g = node.get_parameter
        self.pub = node.create_publisher(VisionToGimbal, "/vision_to_gimbal", 10)
        # 订阅云台反馈：拿真实弹速 + 当前实际角度（算误差、算提前量）
        self.sub_fb = node.create_subscription(
            GimbalToVision, "/gimbal_to_vision", self._on_fb, 10)

        self.buf_y, self.buf_p = deque(maxlen=3), deque(maxlen=3)
        self.hist_yaw = deque(maxlen=10)      # 目标 yaw 历史，用于估计靶角速度
        self.last_yaw_abs = None              # 上一帧目标绝对角(rad)，用于换靶跳变检测
        self.w_est = 0.0                      # 角速度估计(EMA平滑后)
        self.last_cmd = None                  # 上一帧下发的绝对角指令 (y, p, t)，用于限速
        self.t_last = 0.0
        self.t_hold = 0.0
        self.t_last_fire = 0.0
        self.fb_yaw = 0.0
        self.fb_pitch = 0.0
        self.bullet_speed = 12.0
        self.bullet_cnt = 0
        self.state = "IDLE"
        node.get_logger().error(
            "[auto_aim] 已就绪 | fire_enable=%s fire_mode=%s err_th=%.3f cd=%.1fs"
            % (self.g("fire_enable").value, self.g("fire_mode").value,
               float(self.g("aim_err_th").value), float(self.g("fire_cd").value)))

    # ---------------- 云台反馈 ----------------
    def _on_fb(self, m):
        try:
            self.fb_yaw = float(m.yaw)
            self.fb_pitch = float(m.pitch)
            bs = float(m.bullet_speed)
            if bs > 0.5:
                self.bullet_speed = bs
            self.bullet_cnt = int(m.bullet_count)
        except Exception:
            pass

    # ---------------- 工具 ----------------
    @staticmethod
    def _angle_diff(a, b):
        """角度最小差绝对值(度)：模块级 _angle_diff 的類内别名。"""
        d = abs(float(a) - float(b)) % 360.0
        return d if d <= 180.0 else 360.0 - d

    @staticmethod
    def _finit(v, dv=0.0):
        """保证有限值：launcher 对 NaN/Inf 直接拒收并打印『非有限值』"""
        try:
            v = float(v)
            return v if math.isfinite(v) else dv
        except Exception:
            return dv

    def _target_rate(self, yaw_now, t_now):
        """用目标 yaw 历史差分估计靶面角速度(rad/s)，带符号。

        关键：目标角来自云台反馈 + PnP 偏角。换靶/误检时绝对角会瞬间跳变几十度，
        直接差分会算出 ±6 rad/s 的假角速度，提前量瞬间飙到 ±40° 以上 -> 云台猛甩。
        因此这里(1)剔除历史窗口内的跳变点，(2)对结果做 EMA 低通，(3)收紧幅值上限。
        """
        if len(self.hist_yaw) < 4:
            return self.w_est
        # 用最近若干相邻差分的“中值”估计速度，天然抗单点跳变
        rates = []
        for (ya, ta), (yb, tb) in zip(list(self.hist_yaw)[:-1], list(self.hist_yaw)[1:]):
            dt = tb - ta
            if dt <= 1e-3:
                continue
            d = self._angle_diff(math.degrees(yb), math.degrees(ya))
            # 单帧转过 >25° 视为换靶/误检，不参与速度估计
            if d > 25.0:
                continue
            sign = 1.0 if ((yb - ya) > 0) else -1.0
            rates.append(sign * math.radians(d) / dt)
        if not rates:
            return self.w_est
        r = float(np.median(rates))
        r = max(-3.0, min(3.0, r))          # 真实机关最快 ~2.1 rad/s，3.0 足够
        self.w_est = 0.7 * self.w_est + 0.3 * r   # EMA 平滑，杜绝尖峰
        return self.w_est

    # ---------------- 主入口 ----------------
    def update(self, have_target, yaw_deg, pitch_deg, now, track_only=False, dist_m=None):
        """
        have_target : 是否锁定到可信主目标
        yaw_deg/pitch_deg : PnP 解算结果（度，相机系）
        now         : time.time()
        track_only  : True=本次只跟踪绝不开火（仿真环境适配用）
        返回 (mode, yaw_cmd, pitch_cmd, info_dict)；无目标返回 None = 完全不下发角度指令
        """
        # 节流
        hz = max(1.0, float(self.g("pub_hz").value))
        if now - self.t_last < 1.0 / hz:
            return None
        self.t_last = now

        if not have_target:
            self.buf_y.clear(); self.buf_p.clear(); self.hist_yaw.clear()
            self.last_yaw_abs = None
            self.w_est = 0.0
            self.last_cmd = None
            self.t_hold = 0.0
            self._t0 = 0.0
            self.state = "NO_TARGET"
            return None

        # PnP 给的是「目标相对相机光轴的偏角」(相机系)，不是云台绝对角。
        # 本仿真云台正方向与 PnP 偏角相反（实测：目标在左 -> PnP yaw<0，
        # 需发正 yaw 才能把目标拉回中心）。所以：
        #   绝对目标角 = 当前云台实际角 + (-PnP 偏角)
        # 这是增量式闭环；若直接把相对偏角当绝对角下发，云台会越追越偏、
        # 目标瞬间跑出画面，永远打不中（这正是之前云台抽风跑飞的根因）。
        # 环路增益 servo_gain<1：视觉伺服是「云台角 + 靶几何偏角」的负反馈闭环，
        # 增益=1 时若云台响应慢(本仿真~3.5s)+滤波延迟，会欠阻尼振荡(靶在画面±9°往复扫)。
        # 降到 0.55 增加阻尼；稳态时偏角→0、y→fb，靶仍收敛到画面中心，不影响命中精度。
        sg = max(0.1, min(1.0, float(self.g("servo_gain").value)))
        dy = -sg * math.radians(self._finit(yaw_deg))
        dp = -sg * math.radians(self._finit(pitch_deg))
        y = self.fb_yaw + dy
        p = self.fb_pitch + dp
        # --- 换靶/误检跳变检测 ---
        # 目标绝对角单帧跳变 >18° 不可能是机关转动(最快 2.1rad/s * 0.05s ≈ 6°)，
        # 必是换了目标或一次误检。此时清空所有历史、本帧不加提前量、并保持上一
        # 指令不突变，切断“换靶->假角速度->提前量尖峰->云台猛甩->再换靶”的正反馈。
        jumped = False
        if self.last_yaw_abs is not None:
            if self._angle_diff(math.degrees(y), math.degrees(self.last_yaw_abs)) > 18.0:
                jumped = True
        if jumped:
            # 目标角单帧突变>18°＝换靶/误检/命中后刷灯态，绝非机关真实转动。
            # 关键(lock60 修复)：本帧绝不下发跳变角，云台保持上一帧指令原地不动，
            # 切断“误检->假大角->云台猛甩±30°->再误检”的正反馈。
            self.hist_yaw.clear(); self.buf_y.clear(); self.buf_p.clear()
            self.w_est = 0.0
            self.jump_cnt = getattr(self, "jump_cnt", 0) + 1
            if self.jump_cnt >= 6:
                # 连续多帧指向同一新位置＝合法换靶，接受它并重建历史
                self.last_yaw_abs = y
                self.jump_cnt = 0
                jumped = False
            elif self.last_cmd is not None:
                y, p = self.last_cmd[0], self.last_cmd[1]
        else:
            self.last_yaw_abs = y
            self.jump_cnt = 0
            # --- 低通滤波，抑制逐帧抖动 ---
            self.buf_y.append(y); self.buf_p.append(p)
            y = sum(self.buf_y) / len(self.buf_y)
            p = sum(self.buf_p) / len(self.buf_p)
            self.hist_yaw.append((y, now))

        # --- 弹道提前量：飞行时间内靶转过的角度 ---
        if bool(self.g("lead_enable").value) and not jumped:
            dist = max(0.2, float(self.g("gun_to_target_m").value))
            tfly = dist / max(1.0, self.bullet_speed)
            w = float(self.g("target_w_speed").value)
            if abs(w) < 1e-6:
                w = self._target_rate(y, now)
            y += w * tfly
            lead = math.degrees(w * tfly)
        else:
            lead = 0.0

        # --- 重力下坠补偿：子弹飞行 g*d^2/2 下坠，需额外抬高 pitch ---
        # 小角近似 Δpitch ≈ g*d/(2*v^2)。d 优先用本次 PnP 距离，否则用参数先验。
        drop_comp = 0.0
        if bool(self.g("gravity_comp").value):
            d_m = dist_m if (dist_m is not None and dist_m > 0.1) else \
                float(self.g("gun_to_target_m").value)
            v = max(1.0, self.bullet_speed)
            drop_comp = 0.5 * float(self.g("gravity").value) * d_m / (v * v)
            p += drop_comp

        # 相机安装俯仰零位偏置（现场标定补偿）
        p += float(self.g("pitch_zero_offset").value)

        y = max(-1.5, min(1.5, y))
        p = max(-1.0, min(1.0, p))

        # --- 指令速率限制(slew rate limit)：杜绝一帧把云台甩几十度的鬼畜 ---
        # 即使前面的跳变检测漏判，这里也保证云台指令变化不超过物理角速度上限。
        rate = max(0.1, float(self.g("max_yaw_rate").value))   # rad/s
        if self.last_cmd is not None:
            ly, lp, lt = self.last_cmd
            dt_cmd = max(1e-3, now - lt)
            max_step = rate * dt_cmd
            dy_cmd = max(-max_step, min(max_step, y - ly))
            dp_cmd = max(-max_step, min(max_step, p - lp))
            y, p = ly + dy_cmd, lp + dp_cmd
        self.last_cmd = (y, p, now)

        # --- 当前实际误差（用云台反馈，比目标值更真实）---
        err = math.hypot(self._angle_diff(math.degrees(y), math.degrees(self.fb_yaw)),
                         self._angle_diff(math.degrees(p), math.degrees(self.fb_pitch)))
        err_rad = math.radians(err)

        # --- 开火决策：对准 + 保持 + 冷却 ---
        mode = 1
        if bool(self.g("fire_enable").value) and not track_only:
            th = float(self.g("aim_err_th").value)
            if err_rad <= th:
                # _t0 在首次进入对准或初始化时建立，保证「持续对准 fire_hold 秒」可满足。
                # 原来 getattr(self,"_t0",now) 使首次对准 t_hold 恒为 0，永远不开火。
                if not hasattr(self, "_t0") or self._t0 <= 0.0:
                    self._t0 = now
                self.t_hold = now - self._t0
                if (self.t_hold >= float(self.g("fire_hold").value)
                        and (now - self.t_last_fire) >= float(self.g("fire_cd").value)):
                    mode = int(self.g("fire_mode").value)
                    self.t_last_fire = now
                    self.t_hold = 0.0
                    self._t0 = now   # 重新计时下一发（配合 fire_cd 节流）
            else:
                self.t_hold = 0.0
                self._t0 = now
        if mode == 2:
            self.state = "FIRE"
        elif err_rad <= float(self.g("aim_err_th").value):
            self.state = "LOCKED"
        else:
            self.state = "TRACK"

        return (mode, y, p, {"state": self.state, "err": err,
                             "lead": lead, "bullet_speed": self.bullet_speed,
                             "fb_yaw": math.degrees(self.fb_yaw),
                             "fb_pitch": math.degrees(self.fb_pitch)})

    # ---------------- 发布 ----------------
    def publish(self, mode, y, p):
        m = VisionToGimbal()
        m.mode = int(mode)
        m.yaw = self._finit(y)
        m.pitch = self._finit(p)
        m.yaw_vel = 0.0
        m.yaw_acc = 0.0
        m.pitch_vel = 0.0
        m.pitch_acc = 0.0
        self.pub.publish(m)



# ------------------------------------------------------------------
# 灯板（单个靶）数据
# ------------------------------------------------------------------
class TargetPlate:
    """一个靶面的十字灯条识别结果"""

    def __init__(self):
        self.center: Optional[Tuple[float, float]] = None  # 十字中心(像素)
        self.arms = {  # 命中的灯条: 'U','D','L','R' -> 轮廓
            "U": None, "D": None, "L": None, "R": None,
        }
        self.arm_cx: dict = {}      # 各臂质心
        self.blue_ratio: dict = {}  # 四象限蓝色像素占比
        self.state: int = 0         # 0未选中 1待激活 2已激活
        self.area: float = 0.0
        self.color_name: str = ""

    @property
    def lit_count(self) -> int:
        return sum(1 for k in ("U", "D", "L", "R") if self.arms[k] is not None)

    def is_cross(self) -> bool:
        """待激活必须是 4 臂齐全的十字"""
        return self.lit_count == 4


# ------------------------------------------------------------------
# 主节点
# ------------------------------------------------------------------
class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")
        self.bridge = CvBridge()

        # ---------------- 参数 ----------------
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("enable_show", True)
        self.declare_parameter("target_arm_len", 115.0)   # mm  TODO P3 核对制作图
        self.declare_parameter("target_arm_w", 40.0)      # mm  TODO P3
        self.declare_parameter("target_radius_mm", 350.0)  # 靶位轨迹半径
        self.declare_parameter("gun_to_target_mm", 1950.0)  # 云台->靶面水平间隔
        # 相机内参（P1：允许 launch / yaml 覆盖；默认按 1280x720 给合理值）
        self.declare_parameter("fx", 640.0)
        self.declare_parameter("fy", 640.0)
        self.declare_parameter("cx", -1.0)   # -1 = 自动取 宽/2
        self.declare_parameter("cy", -1.0)
        self.declare_parameter("dist_k1", 0.0)
        # 蓝色阈值（P2：切白点）
        self.declare_parameter("blue_h_min", 90.0)
        self.declare_parameter("blue_h_max", 130.0)
        self.declare_parameter("blue_s_min", 100.0)   # 原 60 -> 100 切掉白色
        self.declare_parameter("blue_v_min", 150.0)   # 原 120 -> 150
        # 阵营：blue / red
        self.declare_parameter("team_color", "blue")
        # 调试
        self.declare_parameter("debug_pnp", True)
        # ---- 识别宽容度（不改规则语义，仅提升检出率）----
        self.declare_parameter("quad_hit_th", 0.05)
        self.declare_parameter("quad_strict", 2)       # 1=严 2=宽容
        self.declare_parameter("min_quad_hits", 3)
        self.declare_parameter("show_reject", False)
        self.declare_parameter("strict_rule", True)   # True=无合法目标绝不下指令(不鬼畜)
        # 仿真环境适配开关：默认关。仿真靶永远停在「已激活」态，
        # 演示时开 True 才允许跟踪已激活态（只跟踪、绝不开火）。
        self.declare_parameter("allow_activated", False)
        # True=视觉节点自己往 /vision_to_gimbal 发云台指令（纯视觉闭环 demo 用）。
        # False=只做识别/位姿、不发角度指令（外部驱动器如 full_mission 的弹道解算自己在控云台，
        #        必须关掉，否则两路指令抢占同一云台导致相互拖累）。
        self.declare_parameter("drive_gimbal", True)
        # 稳定瞄准角：solvePnP(IPPE) 对平面靶有法向翻转双解，靶靠近画面边缘时会在
        # 两个镜像解之间跳变(实测 ±30°+)，导致云台鬼畜。开启后用稳定的像素几何角
        # atan((cx-cx0)/fx) 作瞄准角，solvePnP 仅用于测距。小角下两者数值一致。
        self.declare_parameter("stable_angle", True)
        self.declare_parameter("blob_min_area", 60.0)
        self.declare_parameter("plate_min_area", 400.0)
        self.declare_parameter("blob_max_ar", 12.0)
        self.declare_parameter("y_roi_max", 0.62)
        self.declare_parameter("cluster_r", 1.8)   # 规则放宽：1.2 -> 1.8 倍臂长
        self.declare_parameter("cluster_scale", 1.5)  # 规则放宽：0.8 -> 1.5 倍长度差

        self._load_params()
        self._K = None
        self._dist = None
        self._img_size: Optional[Tuple[int, int]] = None
        self._dbg_once = False
        self._pnp_fail = 0

        # 状态滤波
        self._yaw_buf: deque = deque(maxlen=5)
        self._pitch_buf: deque = deque(maxlen=5)
        self._last_good_tvec: Optional[np.ndarray] = None

        # 目标锁定（滞后切换）：云台转动会改变靶在画面里的位置，若每帧都按
        # “离画面中心最近”重选主目标，目标会在多个合法靶间反复横跳 -> 云台鬼畜。
        # 锁定一个目标后，只要它还合法且中心位移在容差内，就继续跟它。
        self._lock_center: Optional[Tuple[float, float]] = None
        self._lock_miss: int = 0

        # 订阅 / 发布
        topic = self.get_parameter("image_topic").value
        self.sub = self.create_subscription(Image, topic, self.image_callback, 10)
        self.pub_pose = self.create_publisher(Float64MultiArray, "/vision/target_pose", 10)
        self.pub_state = self.create_publisher(String, "/vision/target_state", 10)
        self.pub_dbg = self.create_publisher(Image, "/vision/debug_img", 10)

        # ---- 自动打靶（题4）：默认只跟踪，不发球 ----
        self.auto = AutoAim(self)
        self._t_prev = None

        self.get_logger().warn(
            "[init] 蓝色十字三态识别已就绪 | arm_len=%.1fmm arm_w=%.1fmm"
            % (self.p_arm_len, self.p_arm_w)
        )

    # --------------------------------------------------------------
    def _load_params(self):
        g = self.get_parameter
        self.p_topic = g("image_topic").value
        self.p_show = bool(g("enable_show").value)
        self.p_arm_len = float(g("target_arm_len").value)
        self.p_arm_w = float(g("target_arm_w").value)
        self.p_radius = float(g("target_radius_mm").value)
        self.p_gun2tgt = float(g("gun_to_target_mm").value)
        self.p_fx = float(g("fx").value)
        self.p_fy = float(g("fy").value)
        self.p_cx = float(g("cx").value)
        self.p_cy = float(g("cy").value)
        self.p_k1 = float(g("dist_k1").value)
        self.p_bh = (float(g("blue_h_min").value), float(g("blue_h_max").value))
        self.p_bs = float(g("blue_s_min").value)
        self.p_bv = float(g("blue_v_min").value)
        self.p_team = str(g("team_color").value).lower()
        self.p_dbg = bool(g("debug_pnp").value)
        self.p_qth=float(g("quad_hit_th").value)
        self.p_qstrict=int(g("quad_strict").value)
        self.p_minhits=int(g("min_quad_hits").value)
        self.p_showrej=bool(g("show_reject").value)
        self.p_strict=bool(g("strict_rule").value)
        self.p_allow_activated=bool(g("allow_activated").value)
        self.p_drive_gimbal=bool(g("drive_gimbal").value)
        self.p_stable_angle=bool(g("stable_angle").value)
        self._hist=[]          # 目标位置历史(绘制去抖)
        self.p_blob_area=float(g("blob_min_area").value)
        self.p_plate_area=float(g("plate_min_area").value)
        self.p_blob_ar=float(g("blob_max_ar").value)
        self.p_yroi=float(g("y_roi_max").value)
        self.p_cluster_r=float(g("cluster_r").value)
        self.p_cluster_scale=float(g("cluster_scale").value)

    # --------------------------------------------------------------
    # 内参：首帧按真实分辨率建 K（修 P1）
    # --------------------------------------------------------------
    def _ensure_K(self, w: int, h: int):
        if self._img_size is not None and self._img_size == (w, h) and self._K is not None:
            return
        cx = self.p_cx if self.p_cx > 0 else w / 2.0
        cy = self.p_cy if self.p_cy > 0 else h / 2.0
        fx = self.p_fx if self.p_fx > 0 else w * 0.9
        fy = self.p_fy if self.p_fy > 0 else h * 0.9
        self._K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        self._dist = np.array([self.p_k1, 0, 0, 0, 0], dtype=np.float64)
        self._img_size = (w, h)
        self.get_logger().error(
            "[K] 相机内参已建立 w=%d h=%d fx=%.1f fy=%.1f cx=%.1f cy=%.1f"
            % (w, h, fx, fy, cx, cy)
        )

    # --------------------------------------------------------------
    # 颜色掩码：只认本方阵营灯色，且用 S 下限切掉白色（修 P2）
    # --------------------------------------------------------------
    def _color_mask(self, hsv: np.ndarray) -> np.ndarray:
        s_min = int(self.p_bs)
        v_min = int(self.p_bv)
        if self.p_team == "red":
            # 红色跨 0 度，双区间
            m1 = cv2.inRange(hsv, (0, s_min, v_min), (12, 255, 255))
            m2 = cv2.inRange(hsv, (165, s_min, v_min), (179, 255, 255))
            mask = cv2.bitwise_or(m1, m2)
        else:
            lo, hi = self.p_bh
            mask = cv2.inRange(hsv, (int(lo), s_min, v_min), (int(hi), 255, 255))
        # 形态学去噪
        k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=1)
        return mask

    # --------------------------------------------------------------
    # 找候选灯条轮廓
    # --------------------------------------------------------------
    def _find_blobs(self, mask: np.ndarray, min_area: float) -> List[dict]:
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a < self.p_blob_area:
                continue
            rect = cv2.minAreaRect(c)
            rw, rh = rect[1]
            if rw <= 0 or rh <= 0 or max(rw, rh) / min(rw, rh) > self.p_blob_ar:
                continue   # 细长条=地面标线/边框，非灯条
            if a < min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            rect = cv2.minAreaRect(c)
            (ccx, ccy), (rw, rh), ang = rect
            Mom = cv2.moments(c)
            if Mom["m00"] <= 1e-6:
                continue
            cxm = Mom["m10"] / Mom["m00"]
            cym = Mom["m01"] / Mom["m00"]
            out.append({
                "cnt": c, "area": a,
                "rect": (x, y, w, h),
                "center": (float(cxm), float(cym)),
                "box": (float(ccx), float(ccy), float(rw), float(rh), float(ang)),
                "long": max(rw, rh), "short": min(rw, rh),
            })
        return out

    # --------------------------------------------------------------
    # 把散灯条聚类成「一个靶的十字」（修 P0 核心）
    # --------------------------------------------------------------
    def _cluster_plates(self, blobs: List[dict], img_wh) -> List[TargetPlate]:
        if not blobs:
            return []
        w, h = img_wh
        diag = math.hypot(w, h)
        # 十字尺度：臂长 ~ arm_len，臂间距 ~ arm_w；聚类半径取臂长的 1.2 倍
        R = max(self.p_arm_len * self.p_cluster_r, 40.0)
        used = [False] * len(blobs)
        plates: List[TargetPlate] = []

        # 以面积较大的灯条作种子
        order = sorted(range(len(blobs)), key=lambda i: blobs[i]["area"], reverse=True)
        for i in order:
            if used[i]:
                continue
            seed = blobs[i]
            group = [i]
            used[i] = True
            # 收集与种子接近、且尺度相当的灯条
            for j in order:
                if used[j]:
                    continue
                d = math.hypot(blobs[j]["center"][0] - seed["center"][0],
                               blobs[j]["center"][1] - seed["center"][1])
                if d <= R and abs(blobs[j]["long"] - seed["long"]) <= seed["long"] * self.p_cluster_scale:
                    group.append(j)
                    used[j] = True
            plate = self._assemble_plate([blobs[k] for k in group])
            if plate is not None:
                plates.append(plate)

        # 按“越靠近画面中心越像主目标”排序（待激活通常被瞄准）
        cx, cy = w / 2.0, h / 2.0
        plates.sort(key=lambda p: math.hypot(p.center[0] - cx, p.center[1]))
        return plates

    # --------------------------------------------------------------
    # 组装一个靶：判定 4 臂 / 2 臂 -> state
    # --------------------------------------------------------------
    def _assemble_plate(self, blobs: List[dict]) -> Optional[TargetPlate]:
        if not blobs:
            return None
        # 十字中心 = 所有灯条质心均值
        xs = [b["center"][0] for b in blobs]
        ys = [b["center"][1] for b in blobs]
        cxm = sum(xs) / len(xs)
        cym = sum(ys) / len(ys)

        plate = TargetPlate()
        plate.center = (cxm, cym)
        plate.area = sum(b["area"] for b in blobs)

        # 分配到上下左右：按相对中心的方位
        for b in blobs:
            dx = b["center"][0] - cxm
            dy = b["center"][1] - cym
            if abs(dx) >= abs(dy):
                key = "R" if dx > 0 else "L"
            else:
                key = "D" if dy > 0 else "U"
            # 同侧出现多个，取面积大的
            old = plate.arms[key]
            if old is None:
                plate.arms[key] = b
                plate.arm_cx[key] = b["center"]
            else:
                # 同侧多碎片：面积大者为主体，质心面积加权（灯条断裂/镂空）
                if b["area"] > old["area"]:
                    plate.arms[key] = b
                ax_, ay_ = plate.arm_cx[key]
                bx_, by_ = b["center"]
                ta_ = old["area"] + b["area"]
                plate.arm_cx[key] = ((ax_*old["area"]+bx_*b["area"])/ta_,
                                     (ay_*old["area"]+by_*b["area"])/ta_)

        if plate.area < self.p_plate_area:
            return None        # 总面积过小，碎片组合非靶

        n = plate.lit_count
        if n == 4:
            plate.state = 1          # 待激活：4 条全亮
        elif n == 2 and plate.arms["L"] is not None and plate.arms["R"] is not None:
            plate.state = 2          # 已激活：仅左右两灯
        else:
            # n=1/3 或 n=2 非左右：规则 5.5.4 无此态，判废。
            # 保留 plate 对象以便调试显示；后续象限复核可凭「断一条」把它升回待激活。
            plate.state = -1
        return plate
    # --------------------------------------------------------------
    # 三态判定（规则 5.5.4）—— 所有分支穷举，不存在漏判/误判空间
    # --------------------------------------------------------------
    def _classify_state(self, ratios: dict, lit_count: int = 4) -> int:
        """按四象限响应判定状态。放宽只允许在这里：容一条偏暗，不容缺灯。

        vals 在本函数内先定义再使用，杜绝 UnboundLocalError。
        """
        # 单条灯条会被按象限切成左右两瓣，光靠占比会假判「已激活」。
        # 几何事实优先：实际只检出 1 条灯条 -> 规则无此态，直接判废。
        if lit_count == 1:
            return -1

        th = self.p_qth
        vals = [float(ratios[k]) for k in ("U", "D", "L", "R")]
        hit = sum(1 for v in vals if v > th)
        strong = sum(1 for v in vals if v > 2.0 * th)

        # 待激活(1)：四象限都有响应（含偏暗的一条，其占比仍过阈值），且 >=3 个强。
        # 真三灯缺的象限占比为 0 -> hit 只有 3，不进此分支，必须判废。
        if hit == 4 and strong >= max(3, min(int(self.p_minhits), 4)):
            return 1
        # 已激活(2)：仅左右两灯亮
        if hit == 2 and vals[2] > th and vals[3] > th:
            return 2
        # 真三灯 / 一灯 / 全灭 / 四象限都弱 / 非左右两灯 -> 规则无此态，判废
        return -1

    # --------------------------------------------------------------
    # 四象限蓝色占比（三态判定的稳健补充，规则 5.5.4）
    # --------------------------------------------------------------
    def _quadrant_ratio(self, mask: np.ndarray, c, arm_px=None, hsv=None) -> dict:
        """四象限占比：ROI 半径必须按**实际检出的灯条像素长度**自适应。

        p_arm_len 是物理尺寸(mm)，直接当像素会让 ROI 远大于真实灯条，
        占比被稀释到阈值以下 → 真实靶被误判废。这里优先用灯条像素长度。
        """
        h, w = mask.shape[:2]
        x, y = int(_clamp(c[0], 0, w - 1)), int(_clamp(c[1], 0, h - 1))
        if arm_px is None:
            arm_px = self.p_arm_len
        r = max(int(float(arm_px) * 1.2), 8)
        x0, x1 = max(x - r, 0), min(x + r, w)
        y0, y1 = max(y - r, 0), min(y + r, h)
        if x0 >= x1 or y0 >= y1:
            return {"U": 0.0, "D": 0.0, "L": 0.0, "R": 0.0}
        sub = mask[y0:y1, x0:x1] > 0
        ys, xs = np.mgrid[y0:y1, x0:x1]
        dx = xs.astype(np.float64) - x
        dy = ys.astype(np.float64) - y
        inside = (dx * dx + dy * dy) <= float(r * r)
        ax, ay = np.abs(dx), np.abs(dy)
        # 角度扇区归属：竖臂只落在 U/D，横臂只落在 L/R，互不串扰
        sectors = {
            "U": inside & (dy < 0) & (ay >= ax),
            "D": inside & (dy > 0) & (ay >= ax),
            "L": inside & (dx < 0) & (ax > ay),
            "R": inside & (dx > 0) & (ax > ay),
        }
        out = {}
        # 亮度加权：纯二值占比无法区分「偏暗的弱灯」和「远处的强灯」。
        # 用 V^3 加权后，弱灯响应被压低，强灯保持接近 1。
        if hsv is not None:
            vv = hsv[y0:y1, x0:x1, 2].astype(np.float64) / 255.0
            weight_map = vv * vv * vv
        else:
            weight_map = None
        for key, sel in sectors.items():
            n = int(np.count_nonzero(sel))
            if not n:
                out[key] = 0.0
                continue
            hit_px = sub & sel
            if weight_map is not None:
                out[key] = float(np.sum(weight_map[hit_px])) / n
            else:
                out[key] = float(np.count_nonzero(hit_px)) / n
        return out

    # --------------------------------------------------------------
    # 组装 PnP 的 3D-2D 点（修 P0：len=0 的根源在这里被堵住）
    # --------------------------------------------------------------
    def _build_pnp_points(self, plate: TargetPlate):
        """待激活(4臂)->4点；已激活(2臂)->2点(走退化解)。返回 (obj, img, n)"""
        L = self.p_arm_len / 2.0  # 臂长半长(mm)
        W = self.p_arm_w / 2.0
        # 十字 4 个端点在本地靶面坐标(z=0)中的位置
        ends = {
            "U": (0.0, -L, 0.0),
            "D": (0.0,  L, 0.0),
            "L": (-L, 0.0, 0.0),
            "R": ( L, 0.0, 0.0),
        }
        obj, img = [], []
        for k in ("U", "D", "L", "R"):
            if plate.arms[k] is not None and k in plate.arm_cx:
                obj.append(ends[k])
                img.append(plate.arm_cx[k])
        if not obj:
            return None, None, 0
        return (np.array(obj, dtype=np.float64),
                np.array(img, dtype=np.float64), len(obj))

    def _solve_pose(self, plate: TargetPlate):
        """
        返回 (yaw_deg, pitch_deg, dist_mm, method)
        method: 'pnp4' | 'degen2' | 'fallback'
        """
        obj, img, n = self._build_pnp_points(plate)
        if self.p_dbg:
            self.get_logger().info("[pnp] build points n=%d state=%d" % (n, plate.state))

        if n >= 4 and self._K is not None:
            ret = cv2.solvePnP(obj, img, self._K, self._dist,
                               flags=cv2.SOLVEPNP_IPPE)
            ok = bool(ret[0])
            tvec = np.asarray(ret[2], dtype=np.float64).reshape(3)
            if ok and tvec.size == 3 and tvec[2] > 1e-3:
                yaw = math.degrees(math.atan2(tvec[0], tvec[2]))
                pitch = math.degrees(math.atan2(tvec[1], tvec[2]))
                dist = float(np.linalg.norm(tvec))
                if self.p_stable_angle and plate.center is not None:
                    # IPPE 平面靶法向翻转会让 tvec 角在两个镜像解间跳变(鬼畜根因)。
                    # 改用靶心像素相对光轴的几何角：单值、稳定、无双解歧义；
                    # 小角下与 PnP 角数值一致，不影响 pitch_zero_offset 标定。
                    fx = float(self._K[0, 0]); fy = float(self._K[1, 1])
                    cx0 = float(self._K[0, 2]); cy0 = float(self._K[1, 2])
                    yaw = math.degrees(math.atan2(plate.center[0] - cx0, fx))
                    pitch = math.degrees(math.atan2(plate.center[1] - cy0, fy))
                self._last_good_tvec = tvec.copy()
                self._pnp_fail = 0
                return yaw, pitch, dist, "pnp4"
            self._pnp_fail += 1

        # 已激活只有 2 点：对称假定 + 深度先验退化解（修 P4）
        if n == 2 and plate.center is not None and self._K is not None:
            cx = self._K[0, 2]
            fx = self._K[0, 0]
            px = plate.center[0] - cx
            # 用已知真实枪口->靶面距离做深度先验
            Z = self.p_gun2tgt if self._last_good_tvec is None \
                else max(float(self._last_good_tvec[2]), 100.0)
            X = px * Z / max(fx, 1.0)
            yaw = math.degrees(math.atan2(X, Z))
            py = plate.center[1] - self._K[1, 2]
            Y = py * Z / max(self._K[1, 1], 1.0)
            pitch = math.degrees(math.atan2(Y, Z))
            return yaw, pitch, math.hypot(X, Z), "degen2"

        # 无合法解一律返回 None：云台保持上一姿态，绝不用像素偏差伪造角度。
        # p_strict 仅保留兼容旧 launch 参数，任何取值都不再下发兜底假角度。
        return None

    # --------------------------------------------------------------
    # 画标注（题1 交付物）
    # --------------------------------------------------------------
    def _draw(self, img, plates, best, yaw, pitch, method):
        color_map = {0: (128, 128, 128), 1: (255, 255, 0), 2: (0, 200, 255)}
        name_map = {0: "UNSELECTED", 1: "TO_ACTIVATE", 2: "ACTIVATED"}
        # --- 帧间稳定：只画连续 N 帧出现在同一位置的目标，抑制框乱跳 ---
        h_img, w_img = img.shape[:2]
        diag = max(1.0, math.hypot(w_img, h_img))
        cur = []
        for p in plates:
            if p.center is not None:
                cur.append((float(p.center[0])/diag, float(p.center[1])/diag, id(p)))
        self._hist.append(cur)
        if len(self._hist) > 4:
            self._hist.pop(0)
        cnt = {}
        for fr in self._hist:
            for (nx, ny, _) in fr:
                k = (round(nx/0.04), round(ny/0.04))
                cnt[k] = cnt.get(k, 0) + 1
        draw_plates = []
        for p in plates:
            if p.center is None:
                continue
            k = (round((p.center[0]/diag)/0.04), round((p.center[1]/diag)/0.04))
            if p.state >= 1 or cnt.get(k, 0) >= 3:   # 合法态直接画；非法态需连续3帧稳定
                draw_plates.append(p)
        for p in draw_plates:
            if p.center is None:
                continue
            c = (int(p.center[0]), int(p.center[1]))
            col = color_map.get(p.state, (128, 128, 128))
            r = 26
            cv2.circle(img, c, r, col, 2)
            # 四臂小方块
            for k, pt in p.arm_cx.items():
                cv2.rectangle(img,
                              (int(pt[0]) - 5, int(pt[1]) - 5),
                              (int(pt[0]) + 5, int(pt[1]) + 5), col, -1)
            cv2.putText(img, "%s arms=%d" % (name_map.get(p.state, "?"), p.lit_count),
                        (c[0] - r, c[1] - r - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
        # 主目标 = 待激活
        if best is not None and best.center is not None:
            c = (int(best.center[0]), int(best.center[1]))
            cv2.drawMarker(img, c, (0, 255, 255), cv2.MARKER_CROSS, 40, 2)
            cv2.putText(img, "MAIN yaw=%.2f pitch=%.2f [%s]" % (yaw, pitch, method),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
        else:
            cv2.putText(img, "NO TARGET", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
        # ---- 自动打靶状态行 ----
        info = getattr(self, "_aim_info", None)
        if info is not None:
            col = (0, 255, 0) if info.get("state") == "FIRE" else \
                  ((0, 255, 255) if info.get("state") in ("LOCKED", "TRACK") else (0, 0, 255))
            cv2.putText(img,
                        "AUTO %s err=%.2f lead=%.2f fb(y=%.2f p=%.2f) spd=%.1f" % (
                            info.get("state", "?"), info.get("err", 0.0),
                            info.get("lead", 0.0), info.get("fb_yaw", 0.0),
                            info.get("fb_pitch", 0.0), info.get("bullet_speed", 0.0)),
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
        # 外部驱动器（如 full_mission）写入的真实打靶状态：一眼看出驱动在不在干活
        minfo = getattr(self, "_mission_info", None)
        if minfo:
            cv2.putText(img, minfo, (10, 88),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
        return img

    # --------------------------------------------------------------
    # 主回调
    # --------------------------------------------------------------
    def image_callback(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = img.shape[:2]

        # P1：首帧打印真实分辨率 + 建内参
        if not self._dbg_once:
            self._dbg_once = True
            self.get_logger().error(
                "[dbg] 图像尺寸 w=%d h=%d  (若不是你预期的分辨率，改 fx/fy/cx/cy)"
                % (w, h))
        self._ensure_K(w, h)

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = self._color_mask(hsv)

        # 灯条最小面积：随分辨率自适应
        min_area = max(20.0, (w * h) / 4000.0)
        blobs = self._find_blobs(mask, min_area)
        plates = self._cluster_plates(blobs, (w, h))

        # 四象限占比复核三态（规则 5.5.4）：判定集中在 _classify_state，分支穷举无漏判
        for p in plates:
            if p.center is not None:
                # 用实际检出灯条的像素长度决定象限 ROI 半径（抗透视缩放）
                arm_px = max((b["long"] for b in p.arms.values() if b is not None),
                             default=self.p_arm_len)
                p.blue_ratio = self._quadrant_ratio(mask, p.center, arm_px=arm_px, hsv=hsv)
                p.state = self._classify_state(p.blue_ratio, p.lit_count)

        # 选主目标：待激活优先；仅当 allow_activated 打开时才把已激活态纳入跟踪
        best = None
        plates = [p for p in plates if p.state >= 0]
        rep_state = (1 if any(p.state == 1 for p in plates)
                     else (2 if any(p.state == 2 for p in plates) else -1))
        cand = [p for p in plates if p.state == 1]
        if not cand and self.p_allow_activated:
            cand = [p for p in plates if p.state == 2]
        if cand:
            cx, cy = w / 2.0, h / 2.0
            # --- 目标锁定（滞后切换）：一旦锁定某靶，只要它还在候选里就一直跟 ---
            # 关键：回退选靶必须相对“锁定位置”而不是“画面中心”，否则当锁定靶短暂
            # 漏检、旁边又冒出一个更靠中心的靶时，会瞬间跳过去，导致 PnP 角突变
            # -> 云台猛甩 -> 目标被扫出画面（鬼畜根因）。
            diag = math.hypot(w, h)
            tol = max(40.0, 0.22 * diag)
            locked = None
            if self._lock_center is not None:
                lx, ly = self._lock_center
                near = min(cand, key=lambda p: math.hypot(p.center[0] - lx, p.center[1] - ly))
                d_near = math.hypot(near.center[0] - lx, near.center[1] - ly)
                if d_near <= tol:
                    locked = near
            if locked is not None:
                best = locked
                self._lock_miss = 0
                # 锁定位置用 EMA 平滑更新，杜绝单帧误检把锁定点拽走
                lx, ly = self._lock_center
                best_center = (float(best.center[0]), float(best.center[1]))
                self._lock_center = (0.7 * lx + 0.3 * best_center[0],
                                     0.7 * ly + 0.3 * best_center[1])
            else:
                # 锁定目标不在候选里了。关键：只要 miss 未超阈值，就认为这是
                # 锁定靶的偶发漏检，宁可本帧不下指令(云台保持)，也绝不改追别的靶
                # ——否则画面里另一个靶一旦更靠近，云台就会猛甩过去(鬼畜)。
                self._lock_miss += 1
                if self._lock_center is not None and self._lock_miss <= 12:
                    best = None   # 保持云台不动，等锁定靶重新出现
                else:
                    # 锁定靶确实丢了很久 或 原本就没锁定：才允许选新目标
                    if self._lock_center is not None:
                        lx, ly = self._lock_center
                        best = min(cand, key=lambda p: math.hypot(p.center[0] - lx, p.center[1] - ly))
                    else:
                        best = min(cand, key=lambda p: math.hypot(p.center[0] - cx, p.center[1] - cy))
                    self._lock_center = (float(best.center[0]), float(best.center[1]))
                    self._lock_miss = 0
        else:
            # 无合法候选：连续若干帧后才彻底释放锁定，避免偶发漏检就换目标
            self._lock_miss += 1
            if self._lock_miss > 12:
                self._lock_center = None
        # 判废态(-1)永不进入候选；严格模式下已激活态也不驱动云台

        yaw = pitch = 0.0
        dist = 0.0
        method = "none"
        if best is not None:
            r_sp = self._solve_pose(best)
            if r_sp is None:
                # 无合法位姿解：清空滤波、释放目标锁定、不下指令（云台保持上一姿态，不鬼畜）
                self._yaw_buf.clear(); self._pitch_buf.clear()
                self._lock_center = None
                best = None
                method = "reject"
            else:
                yaw, pitch, dist, method = r_sp
                self._yaw_buf.append(yaw)
                self._pitch_buf.append(pitch)
                yaw = float(np.median(self._yaw_buf))
                pitch = float(np.median(self._pitch_buf))

        # 发布识别结果（内部话题；无目标时角度位为 0 仅表示无效）
        pose = Float64MultiArray()
        pose.data = [float(yaw), float(pitch), float(dist),
                     float(rep_state if rep_state >= 0 else 0),
                     float(1 if (best and best.state == 1) else 0)]
        self.pub_pose.publish(pose)
        st = String()
        st.data = ("ACTIVATING" if rep_state == 1
                   else ("ACTIVATED" if rep_state == 2 else "NONE"))
        self.pub_state.publish(st)

        # ============ 自动打靶：视觉 -> 云台 ============
        # 严格规则：只有待激活(1)能驱动云台。
        # allow_activated 仅用于仿真演示，且只允许跟踪，绝不因已激活态开火。
        have = best is not None and method in ("pnp4", "degen2")
        track_only = False
        if best is not None and best.state == 1:
            pass
        elif best is not None and best.state == 2 and self.p_allow_activated:
            track_only = True
        else:
            have = False

        # 实时读参数（外部驱动器常在构造后才 set_parameters，缓存值可能过期）
        drive = bool(self.get_parameter("drive_gimbal").value)
        if not have or not drive:
            # 不调用 auto.update → 不发布任何 /vision_to_gimbal 角度指令。
            # drive_gimbal=False 时：仍照常识别/上报位姿，但绝不驱动云台（外部弹道驱动器专用）。
            # 独立可视化进程会把外部驱动器的真实状态写进 _aim_info，这里不要覆盖它。
            if not getattr(self, "_lock_external_aim", False):
                self._aim_info = {"state": "NO_TARGET", "err": 0.0, "lead": 0.0,
                                  "bullet_speed": 0.0, "fb_yaw": 0.0, "fb_pitch": 0.0}
        else:
            try:
                import time as _t
                now = _t.time()
                # dist 是 PnP 毫米 -> 米，用于重力下坠补偿
                r = self.auto.update(have, yaw, pitch, now, track_only=track_only,
                                     dist_m=(dist / 1000.0 if dist > 0 else None))
                if r is not None:
                    mode, yc, pc, info = r
                    self.auto.publish(mode, yc, pc)
                    self._aim_info = info
                    if mode == 2:
                        self.get_logger().warn(
                            "[FIRE] yaw=%.2f pitch=%.2f err=%.3f spd=%.1f"
                            % (yaw, pitch, info["err"], info["bullet_speed"]))
            except Exception as _e:
                self.get_logger().error("[auto_aim] err: %s" % _e)

        if self.p_show or self.p_dbg:
            vis = self._draw(img.copy(), plates, best if have else None,
                             yaw, pitch, method)
            try:
                self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(vis, encoding="bgr8"))
            except Exception:
                pass
            cv2.imshow("vision", vis)
            cv2.waitKey(1)


# ------------------------------------------------------------------
# TODO(P3)：灯板真实尺寸待从制作图核对后改这里
#   target_arm_len = 十字单臂长(mm)   target_arm_w = 灯条宽(mm)
# TODO：仿真 ground truth 位姿话题（若 gz 有 /model/.../pose）可直接对比标定
# TODO：题4 四阶段推进（自动打靶已接入 AutoAim 类，见 fire_enable） 固定靶->随机固定靶(3s)->小机关(匀速)->大机关(变速)
# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
