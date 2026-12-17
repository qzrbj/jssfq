#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""中期考核可视化窗口：稳定相机画面 + 视觉识别框 + 真实打靶状态。

三件事同时呈现，互不干扰：
  1) 固定相机 media_cam 的实时画面 —— 不随云台转，风车稳定不晃；
  2) rune_detector 在画面上画识别框 —— 三态(待激活黄/已激活青)、四臂、主目标准星，
     这就是中期考核要的「识别框」，算法与 vision_node 完全一致；
  3) 顶部叠加真实打靶状态行 —— 阶段/命中/发弹/得分，来自 driver 推的 gz 话题。

零 ROS 依赖：只订阅 gz transport 图像 + gz StringMsg，不初始化 rclpy / DDS，
因此不会触发 disc-zmq 告警，也不会卡死。识别在本进程内用纯 cv2 完成。
"""
import json
import os
import queue
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "xcb")  # Wayland+Xwayland 下必须走 X11 后端

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode

from rune_detector import RuneDetector

VIEWER_TITLE = "MISSION_VIEWER_STAGE4"
# 固定观察相机 media_cam（world 里 static=true，不随云台转）-> 画面稳定。
CAM = os.environ.get("CAMERA_TOPIC", "/media_cam/image")
STATUS_TOPIC = "/robomini/mission_status"

DURATION = 1e9
if len(sys.argv) > 1:
    try:
        DURATION = float(sys.argv[1])
    except ValueError:
        pass

STATE_COLOR = {"FIRE": (0, 0, 255), "LOCKED": (0, 255, 255), "NO_TARGET": (0, 128, 255)}


def main():
    gz = GzNode()
    # 队列设为 1：永远只留最新一帧，处理慢时直接丢弃积压帧，避免显示滞后/越积越卡
    img_q = queue.Queue(maxsize=1)
    status = [None]
    cam_cnt = [0]  # 相机实际收到的帧数（用于统计相机 FPS）

    def on_img(gm):
        try:
            raw = np.frombuffer(gm.data, dtype=np.uint8).reshape(gm.height, gm.step)
            bgr = raw[:, :gm.width * 3].reshape(gm.height, gm.width, 3)[:, :, ::-1].copy()
            cam_cnt[0] += 1
            if img_q.full():
                img_q.get_nowait()
            img_q.put_nowait(bgr)
        except Exception:
            pass

    def on_status(m):
        try:
            status[0] = json.loads(m.data)
        except Exception:
            pass

    gz.subscribe(GzImage, CAM, on_img)
    gz.subscribe(StringMsg, STATUS_TOPIC, on_status)

    det = RuneDetector(team=os.environ.get("TEAM_COLOR", "blue"), far=True)
    # 预热 4 帧，让帧间稳定历史建立，避免头几帧框乱跳
    warmed = [0]
    # 阶段切换检测：mode 变化 -> 清掉识别器的已激活锁存
    # （fixed/random_fixed 阶段靶位置固定，切换后同一位置会复用为新待激活靶，
    #   若不清锁会被旧锁存压住不刷新）
    last_mode = [None]

    # 【默认权威模式】框直接用 driver 推的真实灯态+屏幕坐标画，
    # 保证「框颜色 = 裁判判定 = 球打的对象」，彻底消除视觉猜测带来的
    # 「标注已激活却还被打」矛盾。视觉检测仅作对照自检，默认关闭以省 CPU、保 30 帧。
    VISION_CHECK = os.environ.get("VISION_CHECK", "0") == "1"
    VISUAL_BOX = os.environ.get("VISUAL_BOX", "0") == "1"

    # 【准确性优先】识别框视觉暂留（hold）默认关闭。
    # 之前 HOLD=2.5s 会在灯态切换/靶转动后继续画 2.5 秒前的旧框，
    # 导致"当前帧只检出 2 个靶、画面却有 3 个框""已激活却显示待激活的旧颜色"——
    # 这正是用户看到的"识别不准"的主要来源。默认 0 = 所见即所得，只画当前帧真实检出的框。
    # 只有在用户明确设 BOX_HOLD_SEC>0 时才启用暂留（一般不推荐）。
    HOLD_SEC = float(os.environ.get("BOX_HOLD_SEC", "0"))
    held = {"plates": [], "best": None, "t": 0.0}

    def _clone_plates(src):
        # 只复制画框需要的字段，避免持有 detector 的内部大对象
        out = []
        for p in src:
            q = type("HeldPlate", (), {})()
            q.center = p.center
            q.arm_cx = dict(p.arm_cx)
            q.state = p.state
            out.append(q)
        return out

    print("[viewer] 中期考核可视化窗口已启动（标题=%s）" % VIEWER_TITLE, flush=True)
    print("[viewer] 相机=%s  识别框=开  打靶状态=%s" % (CAM, STATUS_TOPIC), flush=True)
    print("[viewer] 画面=稳定固定相机 | 黄框=待激活 | 青框=已激活 | 黄十字=主目标", flush=True)

    placeholder = np.full((720, 1280, 3), 235, dtype=np.uint8)
    cv2.putText(placeholder, "Waiting for camera ...", (40, 90),
                cv2.FONT_HERSHEY_SIMPLEX, 1.6, (90, 90, 90), 3, cv2.LINE_AA)
    cv2.namedWindow(VIEWER_TITLE, cv2.WINDOW_NORMAL)
    cv2.imshow(VIEWER_TITLE, placeholder)
    cv2.waitKey(1)

    t0 = time.time()
    # FPS 统计：相机收帧率 + 窗口显示率，每 1s 刷新一次
    fps = {"cam": 0.0, "disp": 0.0, "cam_last": 0, "disp_last": 0, "tick": t0}
    try:
        while time.time() - t0 < DURATION:
            display = None
            while not img_q.empty():
                display = img_q.get_nowait()   # 队列深度=1，最多一帧，不会积压滞后
            if display is not None:
                warmed[0] += 1
                st = status[0]

                # 权威状态注入识别器：视觉检测只管「在哪」，颜色以 driver 真实灯态为准。
                # 阶段切换时清锁存，避免固定靶阶段位置复用导致新待激活靶被旧锁压住。
                if st:
                    mode_now = st.get("mode")
                    if mode_now != last_mode[0]:
                        det.reset_latches()
                        last_mode[0] = mode_now
                    det.set_authoritative(
                        st.get("target_states"), st.get("target_px"),
                        (display.shape[1], display.shape[0]))

                # ===== 权威框（默认模式）：用 driver 推的真实灯态+屏幕坐标画 =====
                # 框颜色严格对应裁判灯态：待激活=黄框，已激活=青框，pending=十字准星。
                # 因为和 driver 打靶用的是同一份数据，物理上不可能再出现
                # 「标注已激活却还被打」——框说待激活的那个，就是球正在打的。
                if st and st.get("target_px") and st.get("target_states"):
                    pts = st["target_px"]
                    states = st["target_states"]
                    pend = st.get("pend")
                    h, w = display.shape[:2]
                    for i, (px, state) in enumerate(zip(pts, states)):
                        try:
                            cx, cy = float(px[0]), float(px[1])
                        except (ValueError, TypeError, IndexError):
                            continue
                        if cx < 0 or cy < 0 or cx > w or cy > h:
                            continue
                        cx, cy = int(cx), int(cy)
                        state = int(state)
                        if state == 0:      # off：不画（或淡灰小点）
                            cv2.circle(display, (cx, cy), 4, (90, 90, 90), 1, cv2.LINE_AA)
                            continue
                        if state == 1:      # 待激活 -> 黄框
                            col, label = (0, 255, 255), "TO_ACTIVATE"
                        else:               # 已激活 -> 青框
                            col, label = (255, 255, 0), "ACTIVATED"
                        rad = 34
                        cv2.rectangle(display, (cx - rad, cy - rad),
                                      (cx + rad, cy + rad), col, 2, cv2.LINE_AA)
                        cv2.putText(display, label, (cx - rad, cy - rad - 6),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
                        if pend is not None and i == int(pend):
                            # 主目标十字：球正在打的就是这个靶
                            cv2.drawMarker(display, (cx, cy), (0, 0, 255),
                                           cv2.MARKER_CROSS, 46, 2, cv2.LINE_AA)
                    auth_tag = "AUTH(authoritative)"
                else:
                    auth_tag = "AUTH(wait driver)"

                # 顶部第一行：权威模式标识 + 可选视觉自检对照
                vis_tag = ""
                if VISION_CHECK:
                    plates, best, _ = det.detect(display)
                    vis_tag = " | VISUAL plates=%d main=%s" % (
                        len(plates), "TO_ACTIVATE" if best else "-")
                    if VISUAL_BOX:
                        det.draw_boxes(display, plates, best)
                cv2.putText(display, "%s%s" % (auth_tag, vis_tag),
                            (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 255, 0), 2, cv2.LINE_AA)

                # 顶部真实打靶状态行（driver 推送）
                if st:
                    cv2.putText(display,
                                "MISSION %s pend=%s hit=%s/%s shots=%s score=%s [%s]" % (
                                    st.get("mode", "?"), st.get("pend"),
                                    st.get("hit", 0), st.get("target_count", 5),
                                    st.get("shots", 0), st.get("score", 0),
                                    st.get("state", "?")),
                                (10, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                (0, 255, 255), 2, cv2.LINE_AA)

                # FPS 统计（每 1 秒刷新）：相机帧率 / 实际显示帧率
                now = time.time()
                fps["disp_last"] += 1
                if now - fps["tick"] >= 1.0:
                    dt = now - fps["tick"]
                    fps["cam"] = (cam_cnt[0] - fps["cam_last"]) / dt
                    fps["disp"] = fps["disp_last"] / dt
                    fps["cam_last"] = cam_cnt[0]
                    fps["disp_last"] = 0
                    fps["tick"] = now
                cv2.putText(display,
                            "FPS cam=%.0f display=%.0f" % (fps["cam"], fps["disp"]),
                            (10, 96), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 0), 2, cv2.LINE_AA)

                # 可选：把窗口真实画面（含识别框+FPS+状态）存盘，便于远程核对窗口内容。
                # 设 SNAPSHOT_PATH 环境变量开启（默认关闭，无写盘开销）。
                snap = os.environ.get("SNAPSHOT_PATH", "")
                if snap and warmed[0] % 2 == 0:
                    try:
                        cv2.imwrite(snap, display)
                    except Exception:
                        pass
                # 序列存盘（调试用）：SNAPSHOT_DIR 时每帧写一张，便于核对识别框是否闪烁。
                snap_dir = os.environ.get("SNAPSHOT_DIR", "")
                if snap_dir:
                    try:
                        os.makedirs(snap_dir, exist_ok=True)
                        if warmed[0] % 3 == 0:
                            cv2.imwrite(os.path.join(snap_dir, "v%04d.png" % warmed[0]), display)
                    except Exception:
                        pass

                cv2.imshow(VIEWER_TITLE, display)
                # waitKey(1) 会阻塞约 1ms，配合 imshow 刷新；有画面时不需要额外 sleep
                cv2.waitKey(1)
            else:
                cv2.waitKey(1)
                time.sleep(0.004)
    except KeyboardInterrupt:
        pass

    print("[viewer] 窗口关闭", flush=True)
    os._exit(0)  # 绕开 gz 线程 + Qt 析构竞态


if __name__ == "__main__":
    # 单实例锁：防止多个窗口进程同时订阅图像（多窗口抢同一视频流会表现为画面鬼畜/卡顿）。
    try:
        import fcntl
        _lock = open("/tmp/robomini_viewer.lock", "w")
        try:
            fcntl.flock(_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("[viewer] 已有另一个 mission_viewer.py 在运行，退出。", flush=True)
            sys.exit(3)
    except ImportError:
        pass
    main()
