#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC 端一键启动俯拍真值链路：usb_cam (1280x720@30fps MJPG) + apriltag_ros + gt_velocity_node。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory("gt_vision")
    usb_cam_cfg = os.path.join(pkg, "config", "usb_cam_dcxw100.yaml")
    apriltag_cfg = os.path.join(pkg, "config", "apriltag_36h11.yaml")
    gt_vel_cfg = os.path.join(pkg, "config", "gt_velocity.yaml")

    video_dev_arg = DeclareLaunchArgument("video_device", default_value="/dev/video0")
    enable_cam_arg = DeclareLaunchArgument("enable_camera", default_value="true")

    usb_cam_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="overhead_usb_cam",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_camera")),
        parameters=[usb_cam_cfg, {"video_device": LaunchConfiguration("video_device")}],
        remappings=[
            ("image_raw", "/overhead/image_raw"),
            ("camera_info", "/overhead/camera_info"),
        ],
    )

    apriltag_node = Node(
        package="apriltag_ros",
        executable="apriltag_node",
        name="overhead_apriltag",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_camera")),
        parameters=[apriltag_cfg],
        remappings=[
            ("image_rect", "/overhead/image_raw"),
            ("camera_info", "/overhead/camera_info"),
        ],
    )

    gt_vel_node = Node(
        package="gt_vision",
        executable="gt_velocity_node",
        name="gt_velocity_node",
        output="screen",
        parameters=[gt_vel_cfg],
    )

    return LaunchDescription([video_dev_arg, enable_cam_arg, usb_cam_node, apriltag_node, gt_vel_node])
