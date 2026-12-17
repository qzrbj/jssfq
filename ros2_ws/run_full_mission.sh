#!/usr/bin/env bash
# ROBOMINI 中期考核 —— 四阶段能量机关全打通一键演示
#   固定靶(fixed) -> 随机固定靶(random_fixed) -> 小能量机关(small 匀速) -> 大能量机关(big 变速)
#   每阶段击中 5 靶自动推进；全程约 55 秒；四阶段共 20 靶、满分 900。
#
# 用法：
#   ./run_full_mission.sh              # 自动起仿真 + 跑四阶段 + 结束清理
#   ./run_full_mission.sh --show       # 附带独立可视化窗口（窗口崩了也不影响打靶）
#   ./run_full_mission.sh --seed 7     # 固定随机种子（复现同一组随机靶位）
#   ./run_full_mission.sh --keep-sim   # 结束后保留仿真进程（便于接着手动观察）
#
# 说明：脚本在一个终端内完成「启动仿真 -> 等待就绪 -> 驱动打靶 -> 清理」，
#       驱动与仿真通过 GZ_PARTITION=robomini 走 gz transport 直连，绕开沙箱内 ros_gz_bridge 的图像/类型支持问题。
set -e
cd "$(dirname "$0")"

# ===== 单实例锁：同一时刻只允许一个演示脚本运行 =====
# 之前反复运行时旧 driver 没杀干净，多个 driver 同时选靶/发云台命令/发灯态，
# 互相覆盖 -> pend 乱跳、云台鬼畜、命中失效、卡死。这里用 flock 彻底杜绝。
exec 9>/tmp/robomini_mission.lock
if ! flock -n 9; then
  echo "[错误] 演示锁被占用（上一次的脚本/仿真没退干净）。执行下面一行解锁后重跑：" >&2
  echo "  pkill -9 -f 'run_full_mission.sh'; pkill -9 -f 'run_visual.sh'; pkill -9 -f 'full_mission.py'; pkill -9 -f 'mission_viewer.py'; pkill -9 -f '[g]z sim'; rm -f /tmp/robomini_mission.lock" >&2
  echo "  说明：锁会被后台仿真进程继承，光杀 driver 不够；rm 锁文件是最稳的兜底。" >&2
  exit 1
fi

# ===== 启动前强制清理残留进程（关键！）=====
# 用 SIGKILL，确保上次的 driver/viewer/sim 真正退出，不残留僵尸状态机。
echo "[0/3] 清理残留仿真/驱动/窗口进程..."
pkill -9 -f '[f]ull_mission.py'      2>/dev/null || true
pkill -9 -f '[m]ission_viewer.py'    2>/dev/null || true
pkill -9 -f '[s]im.launch.py'        2>/dev/null || true
pkill -9 -f '[g]z sim'               2>/dev/null || true
pkill -9 -f '[g]z-sim'               2>/dev/null || true
sleep 1

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=${GZ_PARTITION:-robomini}
export DISPLAY=${DISPLAY:-:0}
export QT_QPA_PLATFORM=xcb          # Wayland+Xwayland 下 cv2 窗口必须走 X11 后端
# 仿真速率（real_time_factor）：默认满速 1.0。
# 关键：画面帧率 ≈ 仿真速率 × 相机update_rate(30)。降仿真速率虽然让打靶变慢，
# 但会把画面帧率一起拖垮（0.25×15=4帧）——这是之前只有 4 帧的根因。
# 现在帧率与打靶节奏解耦：画面保持满速 30 帧；"打靶慢而准"由 full_mission.py
# 的开火确认机制（FIRE_HOLD/FIRE_CD）控制，不再靠降低仿真速率。
# 想让整个仿真慢放（画面也会变慢）：SIM_RATE=0.5 ./run_full_mission.sh --show
export SIM_RATE=${SIM_RATE:-1.0}

KEEP_SIM=0
SHOW_VIEWER=0
MISSION_ARGS=()
for a in "$@"; do
  case "$a" in
    --keep-sim) KEEP_SIM=1 ;;
    --show) SHOW_VIEWER=1 ;;   # 只让本脚本另开可视化进程，不传给 full_mission.py
    *) MISSION_ARGS+=("$a") ;;
  esac
done

echo "[1/3] 启动 Gazebo 仿真（无头，速率 SIM_RATE=$SIM_RATE）..."
rm -f /tmp/launch_params_*.yaml
# 关键：纯 gz 驱动(full_mission.py)自己推灯态/模式并直连打靶。必须关掉 rune_referee /
# launcher_node（设 start_referee:=false），否则 referee 的第二份状态机也在推
# /rune/blue/lights，两套随机靶位互相覆盖 -> 画面靶灯条高频一闪一闪。
ros2 launch robomini_sim sim.launch.py gui:=false partition:="$GZ_PARTITION" sim_rate:="$SIM_RATE" start_referee:=false 9>&- > /tmp/robomini_full_sim.log 2>&1 &
SIM_PID=$!
VIEWER_PID=""

cleanup() {
  # 先杀本脚本拉起的 viewer / sim（SIGKILL，gz 子进程对 SIGTERM 常常无响应）
  if [ -n "$VIEWER_PID" ]; then
    kill -9 "$VIEWER_PID" 2>/dev/null || true
  fi
  if [ "$KEEP_SIM" -eq 0 ] && [ -n "$SIM_PID" ]; then
    kill -9 "$SIM_PID" 2>/dev/null || true
    pkill -9 -P "$SIM_PID" 2>/dev/null || true
  fi
  # 再兜底清理所有 robomini 残留，确保下次启动是干净的
  if [ "$KEEP_SIM" -eq 0 ]; then
    pkill -9 -f '[f]ull_mission.py'   2>/dev/null || true
    pkill -9 -f '[m]ission_viewer.py' 2>/dev/null || true
    pkill -9 -f '[g]z sim'            2>/dev/null || true
    pkill -9 -f '[g]z-sim'            2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[2/3] 等待机关状态话题就绪..."
for i in $(seq 1 30); do
  if timeout 2 /usr/bin/python3 -c "
import time
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode
gz = GzNode(); got = []
gz.subscribe(StringMsg, '/rune/blue/state', lambda m: got.append(1))
time.sleep(1)
raise SystemExit(0 if got else 1)
" 2>/dev/null; then
    echo "      仿真就绪。"
    break
  fi
  sleep 1
done

if [ "$SHOW_VIEWER" -eq 1 ]; then
  echo "      启动可视化窗口（标题 MISSION_VIEWER_STAGE4：稳定画面 + 识别框 + 打靶状态）..."
  /usr/bin/python3 mission_viewer.py 9>&- > /tmp/robomini_mission_viewer.log 2>&1 &
  VIEWER_PID=$!
fi

echo "[3/3] 四阶段自动打靶开始..."
set +e
/usr/bin/python3 full_mission.py "${MISSION_ARGS[@]}"
RC=$?
set -e
if [ "$RC" -ne 0 ]; then
  echo "[错误] full_mission.py 异常退出，退出码=$RC（请查看终端/日志）" >&2
  exit "$RC"
fi

echo "=== 演示结束 ==="
