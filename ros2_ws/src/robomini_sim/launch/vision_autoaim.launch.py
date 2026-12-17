# -*- coding: utf-8 -*-
"""
vision_autoaim.launch.py —— 视觉识别 + 自动打靶（题1/2/3/4 一体）
==================================================================
【安全流程】先只跟踪，确认枪管跟着靶子转，再开火！

# 1) 只跟踪（默认，绝不开火，安全）
ros2 launch robomini_sim vision_autoaim.launch.py

# 2) 允许开火（枪管对准后才会打）
ros2 launch robomini_sim vision_autoaim.launch.py fire_enable:=true

# 3) 调参示例：放宽对准阈值 + 缩短冷却（打得更勤）
ros2 launch robomini_sim vision_autoaim.launch.py \\
     fire_enable:=true aim_err_th:=0.12 fire_cd:=0.8

# 4) 关闭提前量（对比实验，报告里可写消融）
ros2 launch robomini_sim vision_autoaim.launch.py lead_enable:=false
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        # ---------------- 相机 / 识别 ----------------
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("team_color", default_value="blue"),
        DeclareLaunchArgument("fx", default_value="640.0"),
        DeclareLaunchArgument("fy", default_value="640.0"),
        DeclareLaunchArgument("cx", default_value="-1.0"),
        DeclareLaunchArgument("cy", default_value="-1.0"),
        DeclareLaunchArgument("arm_len", default_value="115.0"),
        DeclareLaunchArgument("arm_w", default_value="40.0"),
        DeclareLaunchArgument("blue_s_min", default_value="100.0"),
        DeclareLaunchArgument("blue_v_min", default_value="150.0"),
        DeclareLaunchArgument("enable_show", default_value="true"),
        DeclareLaunchArgument("debug_pnp", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "allow_activated", default_value="false",
            description="仿真环境适配：true=只跟踪已激活态(不开火)；严格规则下应保持 false"),

        # ---------------- 自动打靶（题4） ----------------
        DeclareLaunchArgument(
            "fire_enable", default_value="false",
            description="开火总开关：false=只跟踪(安全)  true=允许开火"),
        DeclareLaunchArgument("fire_mode", default_value="2",
                              description="1=只跟踪 2=跟踪+开火"),
        DeclareLaunchArgument("aim_err_th", default_value="0.08",
                              description="开火角度误差阈值(rad)，越小越准但越难打"),
        DeclareLaunchArgument("fire_cd", default_value="1.2",
                              description="开火冷却(秒)"),
        DeclareLaunchArgument("fire_hold", default_value="0.10",
                              description="对准保持时间(秒)，防抖动误触"),
        DeclareLaunchArgument("filter_n", default_value="5",
                              description="角度低通滤波窗口"),
        DeclareLaunchArgument("lead_enable", default_value="true",
                              description="弹道提前量开关"),
        DeclareLaunchArgument("bullet_speed", default_value="12.0",
                              description="弹速 m/s（会被 /gimbal_to_vision 覆盖）"),
        DeclareLaunchArgument("gun_to_target_m", default_value="1.95",
                              description="云台到靶面距离 m，算飞行时间用"),
        DeclareLaunchArgument("target_w_speed", default_value="0.0",
                              description="靶角速度 rad/s，0=自动从历史估计"),
        DeclareLaunchArgument("pub_hz", default_value="60.0",
                              description="控制指令发布频率"),
        DeclareLaunchArgument("gravity_comp", default_value="true",
                              description="重力下坠补偿开关"),
        DeclareLaunchArgument("gravity", default_value="9.81",
                              description="重力加速度 m/s^2（与 gz 默认一致）"),
        DeclareLaunchArgument("pitch_zero_offset", default_value="0.09",
                              description="相机安装俯仰零位偏置(rad)，本机仿真实测标定值"),
    ]

    # 显式声明参数类型，避免 ROS2 把 LaunchConfiguration 当成 string
    # 与节点里 declared 的 double/int/bool 冲突（double vs integer / string）
    LC = LaunchConfiguration

    # value_type 必须是 Python 原生类型（str/float/int/bool），不是 Parameter.Type 枚举
    def S(name):
        return ParameterValue(LC(name), value_type=str)

    def D(name):
        return ParameterValue(LC(name), value_type=float)

    def I(name):
        return ParameterValue(LC(name), value_type=int)

    def B(name):
        return ParameterValue(LC(name), value_type=bool)

    params = {
        "image_topic": S("image_topic"), "team_color": S("team_color"),
        "fx": D("fx"), "fy": D("fy"), "cx": D("cx"), "cy": D("cy"),
        "target_arm_len": D("arm_len"), "target_arm_w": D("arm_w"),
        "blue_s_min": D("blue_s_min"), "blue_v_min": D("blue_v_min"),
        "enable_show": B("enable_show"), "debug_pnp": B("debug_pnp"),
        "use_sim_time": B("use_sim_time"),
        "allow_activated": B("allow_activated"),
        "fire_enable": B("fire_enable"), "fire_mode": I("fire_mode"),
        "aim_err_th": D("aim_err_th"), "fire_cd": D("fire_cd"),
        "fire_hold": D("fire_hold"), "filter_n": I("filter_n"),
        "lead_enable": B("lead_enable"), "bullet_speed": D("bullet_speed"),
        "gun_to_target_m": D("gun_to_target_m"),
        "target_w_speed": D("target_w_speed"), "pub_hz": D("pub_hz"),
        "gravity_comp": B("gravity_comp"), "gravity": D("gravity"),
        "pitch_zero_offset": D("pitch_zero_offset"),
    }

    return LaunchDescription(args + [
        Node(package="robomini_sim",
             executable="vision_node",
             name="vision_node",
             output="screen",
             parameters=[params]),
    ])
