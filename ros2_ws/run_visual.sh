#!/usr/bin/env bash
# ROBOMINI 可视化演示 —— 弹出可视化窗口，直接用眼睛看
#   窗口1：视觉识别画面（相机实时画面 + 十字识别框 + 瞄准/开火）—— cv2 "vision" 窗口
#   窗口2（可选 --gz-gui）：Gazebo 3D 场景（场地 / 机关旋转 / 乒乓球飞）
#
# 重要：本机是 Wayland + Xwayland，必须强制 Qt 用 xcb(X11) 后端，cv2 窗口才会真正显示。
#
# 用法：
#   ./run_visual.sh              # 推荐：弹视觉识别窗口，单靶持续跟踪演示（窗口最稳）
#   ./run_visual.sh 30           # 只跑 30 秒
#   ./run_visual.sh --gz-gui     # 额外再开 Gazebo 3D 场景窗口（吃 CPU，打靶会变慢）
#   ./run_visual.sh --four-stage # 跑完整四阶段（默认单靶演示）
set -e
cd "$(dirname "$0")"

# 单实例锁：与 run_full_mission.sh 共用同一把锁，两个入口不能同时跑，
# 否则会有多个 driver 各自选靶/发云台命令 -> pend 乱跳、鬼畜、打不中、卡死。
exec 9>/tmp/robomini_mission.lock
if ! flock -n 9; then
  echo "[错误] 演示锁被占用（上一次的脚本/仿真没退干净）。执行下面一行解锁后重跑：" >&2
  echo "  pkill -9 -f 'run_full_mission.sh'; pkill -9 -f 'run_visual.sh'; pkill -9 -f 'full_mission.py'; pkill -9 -f 'autoaim_demo.py'; pkill -9 -f 'mission_viewer.py'; pkill -9 -f '[g]z sim'; rm -f /tmp/robomini_mission.lock" >&2
  echo "  说明：锁会被后台仿真进程继承，光杀 driver 不够；rm 锁文件是最稳的兜底。" >&2
  exit 1
fi
# 启动前强制清理所有入口的残留（含另一入口的 driver）
echo "[清理] 残留仿真/驱动/窗口进程..."
pkill -9 -f '[f]ull_mission.py'     2>/dev/null || true
pkill -9 -f '[a]utoaim_demo.py'     2>/dev/null || true
pkill -9 -f '[m]ission_viewer.py'   2>/dev/null || true
pkill -9 -f '[s]im.launch.py'       2>/dev/null || true
pkill -9 -f '[g]z sim'              2>/dev/null || true
pkill -9 -f '[g]z-sim'              2>/dev/null || true
sleep 1

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=${GZ_PARTITION:-robomini}
export DISPLAY=${DISPLAY:-:0}
export QT_QPA_PLATFORM=xcb          # 关键：Wayland 下强制 X11 后端，否则 cv2 窗口不显示
# 仿真速率：与 run_full_mission.sh 一致，默认满速 1.0（画面 30 帧）；打靶节奏由 driver 开火确认控制
export SIM_RATE=${SIM_RATE:-1.0}

GZ_GUI=0
FOUR=0
DUR=""
for a in "$@"; do
  case "$a" in
    --gz-gui) GZ_GUI=1 ;;
    --four-stage) FOUR=1 ;;
    --*) : ;;
    *) DUR="$a" ;;
  esac
done

echo "============================================================"
echo " 可视化演示（DISPLAY=$DISPLAY, Qt=xcb）"
echo "   [视觉窗口] 相机画面 + 十字识别框 + 瞄准/开火"
if [ "$GZ_GUI" -eq 1 ]; then echo "   [3D 窗口]   Gazebo 场景（--gz-gui）"; fi
echo "============================================================"

GUI_ARG=false
[ "$GZ_GUI" -eq 1 ] && GUI_ARG=true
echo "[1/3] 启动 Gazebo 仿真 (gui=$GUI_ARG)..."
rm -f /tmp/launch_params_*.yaml
# 纯 gz 驱动打靶：关掉 referee/launcher 节点，避免双状态机同时推灯态导致灯条一闪一闪
ros2 launch robomini_sim sim.launch.py gui:=$GUI_ARG partition:="$GZ_PARTITION" sim_rate:="$SIM_RATE" start_referee:=false 9>&- > /tmp/robomini_visual_sim.log 2>&1 &
SIM_PID=$!
VIEWER_PID=""

cleanup() {
  [ -n "$VIEWER_PID" ] && kill -9 "$VIEWER_PID" 2>/dev/null || true
  kill -9 "$SIM_PID" 2>/dev/null || true
  pkill -9 -P "$SIM_PID" 2>/dev/null || true
  pkill -9 -f '[f]ull_mission.py'   2>/dev/null || true
  pkill -9 -f '[a]utoaim_demo.py'   2>/dev/null || true
  pkill -9 -f '[m]ission_viewer.py' 2>/dev/null || true
  pkill -9 -f '[g]z sim'            2>/dev/null || true
  pkill -9 -f '[g]z-sim'            2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[2/3] 等待仿真就绪..."
for i in $(seq 1 40); do
  if timeout 2 /usr/bin/python3 -c "
import time
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode
gz = GzNode(); got = []
gz.subscribe(StringMsg, '/rune/blue/state', lambda m: got.append(1))
time.sleep(1)
raise SystemExit(0 if got else 1)
" 2>/dev/null; then
    echo "      仿真就绪。视觉窗口即将弹出。"
    break
  fi
  sleep 1
done

echo "[3/3] 启动识别窗口 + 自动打靶..."
if [ "$FOUR" -eq 1 ]; then
  # 四阶段全打通：驱动无 GUI，窗口由独立进程负责，互不拖崩
  /usr/bin/python3 mission_viewer.py 9>&- > /tmp/robomini_mission_viewer.log 2>&1 &
  VIEWER_PID=$!
  /usr/bin/python3 full_mission.py ${DUR:+"$DUR"} || true
else
  # 单靶视觉闭环演示（默认，视觉窗口持续刷新、最稳定）
  /usr/bin/python3 autoaim_demo.py ${DUR:-60} || true
fi

echo "=== 演示结束（窗口随后关闭）==="
