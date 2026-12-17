# -*- coding: utf-8 -*-
"""
vision.launch.py  ——  ROBOMINI 2027 视觉节点启动文件（中期考核版）
覆盖修复：P0 PnP 点收集 / P1 内参占位符 / P2 蓝色阈值抓白点 / P3 灯板尺寸 / P4 已激活退化

用法：
    colcon build --packages-select robomini_sim
    source install/setup.bash
    ros2 launch robomini_sim vision.launch.py

如需临时改参（不必改本文件）：
    ros2 launch robomini_sim vision.launch.py team_color:=red debug_pnp:=true
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("robomini_sim")

    # ---------- 可启动期覆盖的参数 ----------
    args = [
        DeclareLaunchArgument("image_topic",   default_value="/camera/image_raw",
                              description="gz 相机原始图像话题，先 ros2 topic list 确认"),
        DeclareLaunchArgument("team_color",    default_value="blue",
                              description="阵营灯色：blue / red"),
        DeclareLaunchArgument("fx",            default_value="640.0",
                              description="相机焦距 fx；仿真可按 sdf horizontal_fov 反算"),
        DeclareLaunchArgument("fy",            default_value="640.0"),
        DeclareLaunchArgument("cx",            default_value="-1.0",
                              description="-1 = 自动按真实分辨率取 W/2"),
        DeclareLaunchArgument("cy",            default_value="-1.0"),
        DeclareLaunchArgument("arm_len",       default_value="115.0",
                              description="十字单臂长 mm（PnP 真值，待制作图核对）"),
        DeclareLaunchArgument("arm_w",         default_value="40.0",
                              description="灯条宽 mm"),
        DeclareLaunchArgument("blue_s_min",    default_value="100.0",
                              description="提高 S 下限以切掉白色 '+' 号（白色 S≈0）"),
        DeclareLaunchArgument("blue_v_min",    default_value="150.0"),
        DeclareLaunchArgument("enable_show",   default_value="true"),
        DeclareLaunchArgument("debug_pnp",     default_value="true",
                              description="打印 [pnp] build points n=? 定位丢点步骤"),
        DeclareLaunchArgument("use_sim_time",  default_value="true"),
    ]

    # ---------- 节点参数 ----------
    params = {
        "image_topic":  LaunchConfiguration("image_topic"),
        "team_color":   LaunchConfiguration("team_color"),

        # 内参（P1）：cx/cy=-1 交给代码按真实分辨率自动填，修掉 pitch=-21.8° 假值
        "fx":           LaunchConfiguration("fx"),
        "fy":           LaunchConfiguration("fy"),
        "cx":           LaunchConfiguration("cx"),
        "cy":           LaunchConfiguration("cy"),

        # 灯板真实尺寸（P3）：PnP 精度依赖真值，拿到制作图后改这里
        "target_arm_len": LaunchConfiguration("arm_len"),
        "target_arm_w":   LaunchConfiguration("arm_w"),

        # 灯效阈值（P2）：加严后灰色圆盘+白色十字不再被当灯条
        "blue_s_min":   LaunchConfiguration("blue_s_min"),
        "blue_v_min":   LaunchConfiguration("blue_v_min"),

        # 调试开关
        "enable_show":  LaunchConfiguration("enable_show"),
        "debug_pnp":    LaunchConfiguration("debug_pnp"),

        "use_sim_time": LaunchConfiguration("use_sim_time"),
    }

    node = Node(
        package="robomini_sim",
        executable="vision_node",       # 若你 setup.py 里 entry point 叫别的名字，改这里
        name="vision_node",
        output="screen",
        emulate_tty=True,
        parameters=[params],
    )

    return LaunchDescription(args + [node])
