#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RK3588 端侧抗滑闭环一键启动脚本：
  delivery_base (stm32_bridge @ 100 Hz) + slip_estimator (ONNX @ 50 Hz) + asmc_controller (@ 50 Hz)

用法示例（室内对比实验）：
  # 1. 有滑移补偿闭环（圆形轨迹）
  ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=true
  # 2. 无滑移补偿基线（圆形轨迹）
  ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=false
  # 3. 室外大车迁移（仅切换 env:=outdoor）
  ros2 launch asmc_controller antislip_closed_loop.launch.py env:=outdoor path_source:=circle
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    base_share = get_package_share_directory("delivery_base")
    slip_share = get_package_share_directory("slip_estimator")
    asmc_share = get_package_share_directory("asmc_controller")

    env_cfg = LaunchConfiguration("env")
    port_cfg = LaunchConfiguration("serial_port")
    path_cfg = LaunchConfiguration("path_source")
    comp_cfg = LaunchConfiguration("enable_slip_comp")
    model_cfg = LaunchConfiguration("model_type")

    slip_yaml = PythonExpression([
        "'", slip_share, "/config/slip_estimator_' + '", env_cfg, "' + '.yaml'"
    ])
    asmc_yaml = PythonExpression([
        "'", asmc_share, "/config/asmc_' + '", env_cfg, "' + '.yaml'"
    ])

    bridge_node = Node(
        package="delivery_base",
        executable="stm32_bridge",
        name="stm32_bridge",
        output="screen",
        parameters=[
            os.path.join(base_share, "config", "stm32_bridge.yaml"),
            {
                "port": port_cfg,
                "use_slip_compensation_in_odom": comp_cfg,
            },
        ],
    )

    slip_node = Node(
        package="slip_estimator",
        executable="slip_estimator_node",
        name="slip_estimator_node",
        output="screen",
        parameters=[
            slip_yaml,
            {"model_type": model_cfg},
        ],
    )

    asmc_node = Node(
        package="asmc_controller",
        executable="asmc_controller_node",
        name="asmc_controller_node",
        output="screen",
        parameters=[
            asmc_yaml,
            {
                "path_source": path_cfg,
                "enable_slip_compensation": comp_cfg,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("env", default_value="indoor", description="indoor or outdoor"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("path_source", default_value="circle", description="circle | figure8 | nav2_plan"),
        DeclareLaunchArgument("enable_slip_comp", default_value="true"),
        DeclareLaunchArgument("model_type", default_value="gru", description="gru | narx"),
        bridge_node,
        slip_node,
        asmc_node,
    ])
