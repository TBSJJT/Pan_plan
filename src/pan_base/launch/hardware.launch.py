# Copyright 2026 TBSJJT
# SPDX-License-Identifier: Apache-2.0

"""启动四轮底盘的 STM32 串口桥。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """声明实车参数并启动串口桥。"""
    default_params = PathJoinSubstitution(
        [FindPackageShare("pan_base"), "config", "stm32_bridge.yaml"]
    )
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        Node(
            package="pan_base",
            executable="stm32_bridge",
            name="stm32_bridge",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                {
                    "port": ParameterValue(LaunchConfiguration("serial_port"), value_type=str),
                    "cmd_vel_topic": ParameterValue(
                        LaunchConfiguration("cmd_vel_topic"), value_type=str
                    ),
                },
            ],
        ),
    ])
