#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RK3588 端侧抗滑闭环一键启动脚本：
  delivery_base (stm32_bridge @ 100 Hz) + slip_estimator (ONNX @ 50 Hz) + asmc_controller (@ 50 Hz)

所有模式均等待 /asmc/enable 显式使能，补偿需匹配的实车模型和标定。
  # 1. 有滑移补偿闭环（圆形轨迹）
  ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=true
  # 2. 无滑移补偿基线（圆形轨迹）
  ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=false
  # 3. 室外需另行核对桥接及硬件参数
  ros2 launch asmc_controller antislip_closed_loop.launch.py env:=outdoor path_source:=circle
"""

import os
from pathlib import Path
import yaml
import json
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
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
    odom_cfg = LaunchConfiguration("enable_odom_comp")
    model_cfg = LaunchConfiguration("model_type")

    slip_yaml = PythonExpression([
        "'", slip_share, "/config/slip_estimator_' + '", env_cfg, "' + '.yaml'"
    ])
    asmc_yaml = PythonExpression([
        "'", asmc_share, "/config/asmc_' + '", env_cfg, "' + '.yaml'"
    ])

    def validate(context):
        def enabled(key):
            return IfCondition(LaunchConfiguration(key)).evaluate(context)

        if enabled("enable_slip_comp") and not enabled("enable_odom_comp"):
            raise ValueError("Use A (off/off), B (odom only), or C (both).")
        if enabled("enable_odom_comp") and not enabled("run_estimator"):
            raise ValueError("Compensation requires the live estimator")
        def config(path, node):
            return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]

        base = config(LaunchConfiguration("bridge_config").perform(context), "stm32_bridge")
        ctrl = config(asmc_yaml.perform(context), "asmc_controller_node")
        est = config(slip_yaml.perform(context), "slip_estimator_node")
        for key in ("wheel_radius_m", "track_width_m", "skid_steer_chi"):
            if base[key] != ctrl[key] or (enabled("run_estimator") and est[key] != ctrl[key]):
                raise ValueError(f"Geometry mismatch among bridge, controller and estimator: {key}")
        if enabled("run_estimator"):
            from slip_estimator.provenance import validate_export
            kind = model_cfg.perform(context)
            folder = Path(slip_share) / "models"
            name = "narx_baseline.onnx" if kind == "narx" else "gru_imu_slip.onnx"
            model = LaunchConfiguration("model_path").perform(context) or folder / name
            scaler = LaunchConfiguration("scaler_path").perform(context) or folder / "scaler.json"
            validate_export(kind, model, json.loads(Path(scaler).read_text()), est["track_width_m"],
                            est["wheel_radius_m"], est["skid_steer_chi"], 1.0 / est["rate_hz"])
        if ctrl["output_mode"] != "wheel":
            raise ValueError("Dedicated closed-loop launch requires wheel output")
        return []

    bridge_node = Node(
        package="delivery_base",
        executable="stm32_bridge",
        name="stm32_bridge",
        output="screen",
        parameters=[
            LaunchConfiguration("bridge_config"),
            {
                "port": port_cfg,
                "use_slip_compensation_in_odom": odom_cfg,
                "cmd_vel_topic": "/asmc/unused_cmd_vel",
                "feedback_timeout": 0.12, "cmd_timeout": 0.12, "slip_timeout": 0.12,
            },
        ],
    )

    slip_node = Node(
        condition=IfCondition(LaunchConfiguration("run_estimator")),
        package="slip_estimator",
        executable="slip_estimator_node",
        name="slip_estimator_node",
        output="screen",
        parameters=[
            slip_yaml,
            {"model_type": model_cfg, "model_path": LaunchConfiguration("model_path"),
             "scaler_path": LaunchConfiguration("scaler_path")},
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
                "require_slip": odom_cfg,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("env", default_value="indoor", choices=["indoor", "outdoor"]),
        DeclareLaunchArgument("bridge_config", default_value=os.path.join(base_share, "config", "stm32_bridge.yaml")),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("path_source", default_value="circle", description="circle | figure8 | nav2_plan"),
        DeclareLaunchArgument("enable_slip_comp", default_value="false"),
        DeclareLaunchArgument("enable_odom_comp", default_value=comp_cfg),
        DeclareLaunchArgument("run_estimator", default_value=odom_cfg),
        DeclareLaunchArgument("model_path", default_value=""),
        DeclareLaunchArgument("scaler_path", default_value=""),
        DeclareLaunchArgument("model_type", default_value="narx", description="gru | narx"),
        OpaqueFunction(function=validate),
        bridge_node,
        slip_node,
        asmc_node,
    ])
