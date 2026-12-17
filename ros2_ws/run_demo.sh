#!/usr/bin/env bash
# ROBOMINI 自动识别打靶一键启动（带可视化窗口）
# 用法：
#   ./run_demo.sh              # 打 60 秒，开火，弹识别窗口
#   ./run_demo.sh 30           # 打 30 秒
#   ./run_demo.sh 30 --no-show # 无图形界面时不弹窗
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=robomini
/usr/bin/python3 autoaim_demo.py "$@"
