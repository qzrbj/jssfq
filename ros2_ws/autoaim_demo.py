#!/usr/bin/env python3
"""ROBOMINI 自动识别打靶一键演示（带可视化窗口）。

在单进程内串起完整闭环，绕开沙箱里 ros_gz_bridge 不转发图像的问题：
    gz 相机图像 -> VisionNode 识别/位姿 -> 云台+开火指令 -> gz 仿真
    gz 云台实际角度 -> 回灌视觉节点（误差闭环）
    /rune/blue/hit -> 真实命中统计

用法（先 source 环境，或直接跑 run_demo.sh）：
    python3 autoaim_demo.py            # 默认打 60 秒，开火，显示识别窗口
    python3 autoaim_demo.py 30         # 打 30 秒
    python3 autoaim_demo.py 30 --no-show   # 不弹窗口（无图形界面时）
    python3 autoaim_demo.py 30 --no-fire   # 只跟踪不开火
    python3 autoaim_demo.py 30 --no-fix-target  # 跟随裁判随机待激活靶（不锁靶0）

说明：默认把靶0（枪口正前方、已标定靶位）锁为待激活并循环打靶，
      命中后自动把灯态复位，方便持续观察“识别→跟踪→开火→命中”。
      严格三态判定仍保留：真三灯/四弱/单灯一律判废、已激活靶不打。
"""
import json
import os
import queue
import sys
import time

sys.path.insert(0, "/home/linxz/robomini_sim/ros2_ws/src/robomini_sim/robomini_sim")

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.parameter import Parameter

import json_codec
from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from vision_node import VisionNode

CAM = "/world/robomini/model/launcher_blue/link/pitch_link/sensor/camera/image"
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else 60.0
SHOW = "--no-show" not in sys.argv
FIRE = "--no-fire" not in sys.argv
FIX_T0 = "--no-fix-target" not in sys.argv   # 默认锁定靶0为待激活（已标定的正前方靶）


def lock_target0(gz_pub_lights):
    """用 gz 灯态话题把靶0固定为待激活、其余熄灭，绕开裁判的随机选靶。

    这样待激活靶稳定在枪口正前方，pitch_zero_offset=0.09 的标定值才成立，
    演示才能可复现地命中。稳态下裁判不重发，故这里低频压制即可。
    """
    payload = json.dumps({"targets": ["pending", "off", "off", "off", "off"]})
    gz_pub_lights.publish(StringMsg(data=payload))


def center_gimbal(gz):
    """把云台回中，避免上次的残留角度把靶甩出视野。"""
    pub = gz.advertise("/launcher/blue/gimbal", StringMsg)
    payload = json_codec.dumps(json_codec.encode_gimbal(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    for _ in range(6):
        pub.publish(StringMsg(data=payload))
        time.sleep(0.08)


def main():
    gz = GzNode()
    print("[1/3] 云台回中...", flush=True)
    center_gimbal(gz)

    pub_lights = gz.advertise("/rune/blue/lights", StringMsg)
    if FIX_T0:
        for _ in range(10):   # 连续压制裁判首次的 refresh 重发
            lock_target0(pub_lights)
            time.sleep(0.06)
        print("[1.5/3] 已锁定靶0为待激活（正前方、已标定靶位）", flush=True)

    rclpy.init(args=None)
    vn = VisionNode()
    vn.p_show = SHOW          # 弹窗显示识别框（"vision" 窗口）
    vn.p_dbg = False

    # 参数：fire_enable 开关；其余（pitch_zero_offset=0.09 等）用生产默认值
    vn.set_parameters([
        Parameter("fire_enable", value=FIRE),
        Parameter("aim_err_th", value=0.6),   # 放宽以尽快看到打靶
        Parameter("fire_hold", value=0.05),
        Parameter("fire_cd", value=0.4),
    ])
    print("[2/3] 视觉节点就绪 | 开火=%s 时长=%.0fs | 参数: pitch_zero_offset=%.2f gravity_comp=%s"
          % (FIRE, DURATION, float(vn.get_parameter("pitch_zero_offset").value),
             bool(vn.get_parameter("gravity_comp").value)), flush=True)

    pub_gimbal = gz.advertise("/launcher/blue/gimbal", StringMsg)
    pub_fire = gz.advertise("/launcher/blue/fire", StringMsg)
    bridge = CvBridge()
    mon = Node("demo_mon")

    stats = {"frames": 0, "states": {}, "cmds": 0, "fire": 0, "hits": 0,
             "gimbal": None, "first_hit": None}

    def on_gz_state(m):
        try:
            st = json_codec.decode_gimbal_state(m.data)
            fb = GimbalToVision()
            fb.yaw = float(st.yaw)
            fb.pitch = float(st.pitch)
            fb.yaw_vel = float(st.yaw_vel)
            fb.pitch_vel = float(st.pitch_vel)
            fb.bullet_speed = 12.0
            fb.bullet_count = int(st.balls_fired) & 0xFFFF
            vn.auto._on_fb(fb)
            stats["gimbal"] = [round(fb.yaw, 3), round(fb.pitch, 3)]
        except Exception as exc:
            print("gz state parse err:", exc, flush=True)

    gz.subscribe(StringMsg, "/launcher/blue/state", on_gz_state)

    def on_hit(m):
        stats["hits"] += 1
        if stats["first_hit"] is None:
            stats["first_hit"] = m.data[:160]
            print("  >>> 命中! %s" % stats["first_hit"], flush=True)

    gz.subscribe(StringMsg, "/rune/blue/hit", on_hit)

    states_q, cmds_q = [], []
    mon.create_subscription(String, "/vision/target_state", lambda m: states_q.append(m.data), 50)
    mon.create_subscription(VisionToGimbal, "/vision_to_gimbal",
                            lambda m: cmds_q.append((int(m.mode), float(m.yaw), float(m.pitch))), 50)

    img_q = queue.Queue(maxsize=3)

    def on_img(gm):
        # gz 回调线程只做像素转换并入队；cv2.imshow 放到主线程，避免退出时 Qt 线程崩溃
        try:
            raw = np.frombuffer(gm.data, dtype=np.uint8).reshape(gm.height, gm.step)
            bgr = raw[:, :gm.width * 3].reshape(gm.height, gm.width, 3)[:, :, ::-1].copy()
            if img_q.full():
                img_q.get_nowait()
            img_q.put_nowait(bgr)
        except Exception as exc:
            print("img queue error:", repr(exc), flush=True)

    gz.subscribe(GzImage, CAM, on_img)

    print("[3/3] 开始识别打靶 —— 看弹出的 'vision' 窗口，终端显示命中统计，Ctrl+C 停止", flush=True)
    print("=" * 72, flush=True)

    t0 = time.time()
    next_report = t0 + 4.0
    next_lock = t0 + 1.0
    try:
        while time.time() - t0 < DURATION:
            rclpy.spin_once(mon, timeout_sec=0.02)
            # 主线程消费图像并识别（含 imshow），保证 GUI 操作都在主线程
            got_frame = False
            while not img_q.empty():
                bgr = img_q.get_nowait()
                msg = bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
                msg.header.frame_id = "camera_link"
                vn.image_callback(msg)
                stats["frames"] += 1
                got_frame = True
            if not got_frame:
                time.sleep(0.005)
            if FIX_T0 and time.time() > next_lock:
                # 靶0被命中后裁判会把它改 active -> 强制锁回 pending，实现循环打靶演示
                lock_target0(pub_lights)
                next_lock = time.time() + 0.3
            while states_q:
                s = states_q.pop(0)
                stats["states"][s] = stats["states"].get(s, 0) + 1
            while cmds_q:
                mode, yaw, pitch = cmds_q.pop(0)
                stats["cmds"] += 1
                payload = json_codec.dumps(json_codec.encode_gimbal(yaw, pitch, 0.0, 0.0, 0.0, 0.0))
                pub_gimbal.publish(StringMsg(data=payload))
                if mode == 2:
                    pub_fire.publish(StringMsg(data=json_codec.dumps(json_codec.encode_fire(12.0))))
                    stats["fire"] += 1
            if time.time() > next_report:
                print("进度 | 帧=%d 状态=%s 云台=%s 指令=%d 开火=%d 命中=%d"
                      % (stats["frames"], stats["states"], stats["gimbal"],
                         stats["cmds"], stats["fire"], stats["hits"]), flush=True)
                next_report = time.time() + 5.0
    except KeyboardInterrupt:
        print("\n用户中断", flush=True)

    print("=" * 72, flush=True)
    print("结果 | 帧=%d 状态=%s 指令=%d 开火=%d 命中=%d 首次命中=%s"
          % (stats["frames"], stats["states"], stats["cmds"], stats["fire"],
             stats["hits"], stats["first_hit"]), flush=True)
    # gz transport 的订阅回调运行在原生线程，Python 退出时其析构会与 GIL 释放竞争，
    # 触发 Fatal Python error（core dump）。功能已全部完成，这里直接干净退出。
    import os as _os
    sys.stdout.flush()
    sys.stderr.flush()
    _os._exit(0)


if __name__ == "__main__":
    # 单实例锁：与 full_mission.py 共用同一把 driver 锁，防止两个驱动同时在线打架。
    try:
        import fcntl
        _lock = open("/tmp/robomini_driver.lock", "w")
        try:
            fcntl.flock(_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("[demo] 已有另一个 driver（full_mission.py / autoaim_demo.py）在运行，退出。",
                  flush=True)
            sys.exit(3)
    except ImportError:
        pass
    main()
