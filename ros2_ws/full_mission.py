#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROBOMINI 能量机关四阶段全自动打通（纯 gz 直连，零 ROS 依赖）。

设计要点（针对「我这边跑得好、用户那边卡死」的根因）：
    打靶进程原来为了拿一点视觉统计，仍然 rclpy.init() + 创建 VisionNode，
    在用户机器上 DDS(disc-zmq/Cyclone) 通信异常时会反复告警并卡住主循环。
    但打靶本身根本不需要 ROS：瞄准全靠 geometry.solve_ballistic + gz 状态，
    画面/识别全靠独立的 mission_viewer.py 进程。
    因此本进程彻底移除 rclpy / VisionNode / CvBridge，只保留 gz transport：
        gz 机关状态(hub_angle/speed/mode) + 裁判灯态 -> 目标世界坐标(geometry)
        -> 提前量预测 -> solve_ballistic 精确弹道角 -> gz 云台/开火
        -> gz 命中事件 -> RuneStateMachine 判分/换靶/推进 -> gz 灯效/模式

四阶段：fixed(静止) -> random_fixed(3s换靶) -> small(匀速 π/3) ->
        big(变速 a*sin(ω(t-t0))+(2.090-a))。每阶段命中 5 个不同靶自动推进。

用法（先启动 sim.launch.py，再跑本脚本；或直接用 run_full_mission.sh）：
    python3 full_mission.py            # 跑完整场，最多 240s
    python3 full_mission.py 120        # 最多 120s
    python3 full_mission.py --show     # 由启动脚本另开独立可视化窗口；本进程仍无 GUI
    python3 full_mission.py --a=0.95 --omega=1.94   # 指定 big 参数
"""
import json
import math
import os
import queue
import random
import sys
import time

SRC = "/home/linxz/robomini_sim/ros2_ws/src/robomini_sim/robomini_sim"
SRC_PARENT = "/home/linxz/robomini_sim/ros2_ws/src/robomini_sim"
sys.path.insert(0, SRC)
sys.path.insert(0, SRC_PARENT)  # rune_state_machine 使用相对 import，须以包方式导入

# 纯 gz transport + 算法模块，均不依赖 ROS。
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode

import geometry
import json_codec
from robomini_sim.rune_state_machine import RuneStateMachine

TEAM = "blue"
CAM = "/world/robomini/model/launcher_blue/link/pitch_link/sensor/camera/image"
SIDE = TEAM

DURATION = 240.0
# 仿真降速（SIM_RATE<1）时，同样的仿真流程需要更长的真实时间；
# 按速率放大超时预算，保证慢速演示不会中途被超时截断。
try:
    _sim_rate = float(os.environ.get("SIM_RATE", "1.0") or 1.0)
except ValueError:
    _sim_rate = 1.0
if 0 < _sim_rate < 1.0:
    DURATION = max(DURATION, 240.0 / _sim_rate + 30.0)
SHOW = False
VIEWER_REQUESTED = False
_seed = None
big_a = None
big_omega = None
for _a in sys.argv[1:]:
    if _a.startswith("--"):
        if _a.startswith("--seed="):
            _seed = int(_a.split("=", 1)[1])
        elif _a.startswith("--a="):
            big_a = float(_a.split("=", 1)[1])
        elif _a.startswith("--omega="):
            big_omega = float(_a.split("=", 1)[1])
        elif _a == "--show":
            VIEWER_REQUESTED = True  # GUI 交给独立进程；本进程保持无窗口、无 ROS
    else:
        try:
            DURATION = float(_a)
        except ValueError:
            pass

# ---------------------------------------------------------------- 状态机
sm = RuneStateMachine(
    control_mode="auto",
    ammo_mode="unlimited",
    auto_advance=True,
    big_a=big_a,
    big_omega=big_omega,
    target_base_angles=geometry.base_angles_rad(TEAM),
    rng=random.Random(_seed) if _seed is not None else None,
)
rng = sm._rng

# ---------------------------------------------------------------- 瞄准策略
AIM = "ballistic"
BULLET_SPEED = 12.0
MUZZLE = geometry.RUNES[TEAM]["axis"]

# 发射控制（准确性优先：慢而稳，画面仍满速 30 帧，不再靠全局降速）
# 可通过环境变量微调，无需改代码。
def _envf(name, default):
    try:
        return float(os.environ.get(name, str(default)))
    except ValueError:
        return default

FIRE_ERR_TH = _envf("FIRE_ERR_TH", 0.025)   # rad，云台到位误差阈值（更严：瞄得更准才开火）
FIRE_HOLD = _envf("FIRE_HOLD", 0.5)         # s，连续对准保持（更长：稳住才打）
FIRE_CD = _envf("FIRE_CD", 1.2)             # s，开火冷却（更长：打得更慢更从容）
AIM_KP = 1.0

STAGE_SETTLE = _envf("STAGE_SETTLE", 0.8)

METRICS = {"total_hits": 0, "valid_hits": 0, "shots": 0, "frames": 0,
           "stage_log": []}


def main():
    # 不 rclpy.init()：打靶进程零 ROS 节点，杜绝用户机器上 DDS 告警/卡死。
    gz = GzNode()
    pub_lights = gz.advertise(f"/rune/{SIDE}/lights", StringMsg)
    pub_mode = gz.advertise(f"/rune/{SIDE}/mode", StringMsg)
    pub_gimbal = gz.advertise(f"/launcher/{SIDE}/gimbal", StringMsg)
    pub_fire = gz.advertise(f"/launcher/{SIDE}/fire", StringMsg)
    pub_status = gz.advertise("/robomini/mission_status", StringMsg)
    status_sent = [0]
    dbg_first = [True]

    def _dbg(tag):
        if dbg_first[0]:
            print("[dbg-step] %s" % tag, flush=True)

    # ---- gz 回传状态 ----
    st = {"hub": 0.0, "speed": 0.0, "mode": "fixed", "lights": ["off"] * 5,
          "stamp": 0.0, "yaw": 0.0, "pitch": 0.0, "muzzle": list(MUZZLE),
          "balls": 0, "ready": True}

    def on_rstate(m):
        try:
            d = json_codec.decode_rune_state(m.data)
            st["hub"], st["speed"] = d.hub_angle, d.speed
            st["mode"], st["lights"] = d.mode, list(d.targets)
            if d.stamp:
                st["stamp"] = d.stamp
        except Exception:
            pass

    def on_gstate(m):
        # 只记录云台反馈用于误差显示；不再喂给视觉节点（本进程已无视觉节点）。
        try:
            d = json_codec.decode_gimbal_state(m.data)
            st["yaw"], st["pitch"] = d.yaw, d.pitch
            st["muzzle"] = list(d.muzzle)
            st["balls"], st["ready"] = d.balls_fired, d.ready
        except Exception:
            pass

    hit_q = queue.Queue()

    def on_hit(m):
        try:
            hit_q.put(json_codec.decode_hit(m.data))
        except Exception:
            pass

    gz.subscribe(StringMsg, f"/rune/{SIDE}/state", on_rstate)
    gz.subscribe(StringMsg, f"/launcher/{SIDE}/state", on_gstate)
    gz.subscribe(StringMsg, f"/rune/{SIDE}/hit", on_hit)

    # 相机帧只用于统计帧率（证明相机在推流）；不做任何图像识别。
    # 识别/显示完全交给独立 mission_viewer.py 进程。
    img_q = queue.Queue(maxsize=3)

    def on_img(gm):
        try:
            if img_q.full():
                img_q.get_nowait()
            img_q.put_nowait(1)
        except Exception:
            pass

    gz.subscribe(GzImage, CAM, on_img)

    # ---- 下发状态机输出（灯效/模式）----
    last_mode_key = None
    last_lights = None
    last_mode_pub = -1e9

    def sync_outputs(force=False):
        nonlocal last_mode_key, last_lights, last_mode_pub
        snap = sm.snapshot()
        args = sm.mode_command_args()
        key = (args["mode"], args["a"], args["omega"], args["t0"])
        if force or key != last_mode_key:
            try:
                payload = json_codec.dumps(json_codec.encode_mode(**args))
                pub_mode.publish(StringMsg(data=payload))
                last_mode_key = key
                last_mode_pub = time.time()
            except Exception as exc:
                print("mode encode err:", exc, flush=True)
        lights = tuple(int(x) for x in snap["target_states"])
        if force or lights != last_lights:
            pub_lights.publish(StringMsg(data=json_codec.dumps(json_codec.encode_lights(lights))))
            last_lights = lights

    # 云台回中 + 初始下发
    center = json_codec.dumps(json_codec.encode_gimbal(0, 0, 0, 0, 0, 0))
    for _ in range(6):
        pub_gimbal.publish(StringMsg(data=center))
        time.sleep(0.05)
    t0_wall = time.time()
    sm.reset(now=st["stamp"])
    sync_outputs(force=True)
    print("[init] 状态机复位 mode=%s rng_seed=%s big(a=%s,omega=%s)" %
          (sm.mode, _seed, sm.a, sm.omega), flush=True)
    print("[version] PURE-GZ v2 (no ROS/rclpy in driver) — 若终端刷 disc-zmq 告警说明跑的是旧版", flush=True)
    print("=" * 78, flush=True)

    # ---- 主循环 ----
    cur_stage = sm.mode
    stage_start = time.time()
    stage_hits = 0
    t_align = 0.0
    last_fire = -1e9
    next_report = t0_wall + 4.0
    last_cmd_yaw = last_cmd_pitch = 0.0
    stage_seen = {m: 0 for m in ("fixed", "random_fixed", "small", "big")}

    while time.time() - t0_wall < DURATION:
        now_w = time.time()
        sim_now = st["stamp"]

        _dbg("skip ROS spin (pure gz driver)")

        # 消费相机帧计数（不做识别，不卡主循环）
        got = not img_q.empty()
        while not img_q.empty():
            img_q.get_nowait()
            METRICS["frames"] += 1
        _dbg("after image loop frames=%d" % METRICS["frames"])

        # 同步 gz 上报的 hub 角/角速度（移动靶提前量与距离估算依赖）
        sm.on_plugin_state(hub_angle=st["hub"], speed=st["speed"], now=sim_now)

        # 状态机推进（3s 换靶定时器）
        sm.tick(sim_now)
        _dbg("after sm.tick stamp=%s" % sim_now)

        # 处理命中事件
        while not hit_q.empty():
            ev = hit_q.get_nowait()
            METRICS["total_hits"] += 1
            res = sm.on_hit(ev.target, ball=ev.ball, speed=ev.speed,
                            direct=ev.direct, stamp=ev.stamp, now=sim_now)
            if res.valid:
                METRICS["valid_hits"] += 1
                stage_hits += 1
                print("  ✔ 有效命中 mode=%s target=%d +%d分 | 本阶段 %d/5"
                      % (res.reason and sm.mode, res.target, res.score, stage_hits), flush=True)
            else:
                print("  ✘ 无效命中 target=%d reason=%s" % (res.target, res.reason), flush=True)
            sync_outputs()
            if res.stage_completed:
                METRICS["stage_log"].append({
                    "mode": cur_stage, "hits": stage_hits,
                    "t": round(now_w - t0_wall, 1),
                    "score": sm.score,
                })
                print("★ 阶段完成 %s (%d/5) -> 下一阶段 %s | 总分 %d"
                      % (cur_stage, stage_hits, sm.mode, sm.score), flush=True)
                cur_stage = sm.mode
                stage_start = time.time()
                stage_hits = 0
                t_align = 0.0
                stage_seen[cur_stage] = stage_seen.get(cur_stage, 0) + 1
                sync_outputs(force=True)

        sync_outputs()
        _dbg("after sync_outputs")

        # 推真实打靶状态给独立可视化窗口（不再经过任何 ROS 节点）。
        _dbg("before status build")
        try:
            aim_state = ("FIRE" if (now_w - last_fire) < 0.25 else
                         ("LOCKED" if sm.pending is not None else "NO_TARGET"))
            aim_err = math.hypot(last_cmd_yaw - st["yaw"], last_cmd_pitch - st["pitch"])
            # 权威灯态 + 每靶屏幕坐标：窗口据此画框，做到「框=真实状态=球打的对象」。
            # 窗口不再用视觉猜测状态，彻底消除「标注已激活却还被打」的矛盾。
            try:
                img_h, img_w = 540, 960  # 与 world 里 media_cam 分辨率一致
                scr = geometry.target_screen_positions(TEAM, st["hub"], img_w, img_h)
                scr = [[round(float(x), 1), round(float(y), 1)] for x, y in scr]
            except Exception:
                scr = []
            pub_status.publish(StringMsg(data=json.dumps({
                "mode": sm.mode,
                "pend": sm.pending,
                "hit": stage_hits,
                "target_count": sm.target_count,
                "shots": METRICS["shots"],
                "score": sm.score,
                "state": aim_state,
                "err": aim_err,
                "fb_yaw": st["yaw"],
                "fb_pitch": st["pitch"],
                "target_states": list(sm.target_states),  # 0=off 1=待激活 2=已激活
                "hub": st["hub"],
                "target_px": scr,                         # 5 靶屏幕坐标
            })))
            _dbg("after pub_status.publish")
            status_sent[0] += 1
            if status_sent[0] <= 3 or status_sent[0] % 200 == 0:
                print("[driver] 已推送状态 #%d mode=%s pend=%s hit=%d score=%d"
                      % (status_sent[0], sm.mode, sm.pending, stage_hits, sm.score),
                      flush=True)
            dbg_first[0] = False
        except Exception as exc:
            print("[driver] 状态推送异常: %s" % exc, flush=True)

        # ---- 瞄准 + 开火 ----
        pend = sm.pending
        if pend is not None and sm.accepting_hits and (now_w - stage_start) >= STAGE_SETTLE:
            theta = sm.target_angles()[pend]
            d_m = math.dist(st["muzzle"], geometry.target_position(TEAM, theta))
            tfly = d_m / BULLET_SPEED
            hub_future = st["hub"] + st["speed"] * tfly
            theta_future = geometry.wrap_pi(sm._base_angles[pend] - hub_future)
            tgt = geometry.target_position(TEAM, theta_future)
            yaw_cmd, pitch_cmd = geometry.solve_ballistic(
                TEAM, st["muzzle"], tgt, speed=BULLET_SPEED)

            pub_gimbal.publish(StringMsg(data=json_codec.dumps(
                json_codec.encode_gimbal(yaw_cmd, pitch_cmd, 0, 0, 0, 0))))
            last_cmd_yaw, last_cmd_pitch = yaw_cmd, pitch_cmd

            err = math.hypot(yaw_cmd - st["yaw"], pitch_cmd - st["pitch"])
            if err <= FIRE_ERR_TH:
                if t_align <= 0.0:
                    t_align = now_w
                if (now_w - t_align >= FIRE_HOLD) and (now_w - last_fire >= FIRE_CD):
                    pub_fire.publish(StringMsg(data=json_codec.dumps(
                        json_codec.encode_fire(BULLET_SPEED))))
                    METRICS["shots"] += 1
                    last_fire = now_w
                    t_align = now_w
            else:
                t_align = 0.0
        else:
            t_align = 0.0

        if time.time() > next_report:
            print("进度 | t=%.0fs mode=%s stage_hits=%d pend=%s hub=%.2f spd=%.2f "
                  "cmd(y=%.3f,p=%.3f) err=%.3f fb(y=%.2f,p=%.2f) | 帧=%d 发=%d 中=%d"
                  % (now_w - t0_wall, sm.mode, stage_hits, sm.pending,
                     st["hub"], st["speed"], last_cmd_yaw, last_cmd_pitch,
                     math.hypot(last_cmd_yaw - st["yaw"], last_cmd_pitch - st["pitch"]),
                     st["yaw"], st["pitch"],
                     METRICS["frames"], METRICS["shots"], METRICS["valid_hits"]), flush=True)
            next_report = time.time() + 6.0

        # 四阶段全部完成 -> 提前结束
        if len(METRICS["stage_log"]) >= 4:
            print("=== 四阶段全部完成，提前结束 ===", flush=True)
            break

        if not got:
            time.sleep(0.004)

    # ---- 结果 ----
    print("=" * 78, flush=True)
    print("最终结果:", json.dumps({
        "elapsed": round(time.time() - t0_wall, 1),
        "modes_completed": [x["mode"] for x in METRICS["stage_log"]],
        "stage_log": METRICS["stage_log"],
        "valid_hits": METRICS["valid_hits"],
        "total_hits": METRICS["total_hits"],
        "shots": METRICS["shots"],
        "score": sm.score,
        "mode_hits": list(sm.mode_hits),
        "final_mode": sm.mode,
        "frames": METRICS["frames"],
    }, ensure_ascii=False), flush=True)

    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    # 单实例锁：防止多个 driver 同时在线（各自选靶/发云台命令 -> pend 乱跳、打不中）。
    try:
        import fcntl
        _lock = open("/tmp/robomini_driver.lock", "w")
        try:
            fcntl.flock(_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("[driver] 已有另一个 full_mission.py 在运行，退出以避免多驱动打架。",
                  flush=True)
            sys.exit(3)
    except ImportError:
        pass
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断，已安全退出", flush=True)
        os._exit(0)
