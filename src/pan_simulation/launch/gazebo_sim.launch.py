# Copyright 2026 TBSJJT
# SPDX-License-Identifier: Apache-2.0

"""启动 Gazebo Classic 参考底盘、直线起伏场景和四轮差速控制器."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_after_success(process, next_action, failure_reason):
    """上一阶段进程成功退出后，才启动下一阶段."""

    def on_exit(event, _context):
        if event.returncode == 0:
            return [next_action]
        return [EmitEvent(event=Shutdown(reason=failure_reason))]

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def generate_launch_description():
    """组装联调场景和控制器启动顺序."""
    description_share = get_package_share_directory("pan_description")
    sim_share = get_package_share_directory("pan_simulation")
    gazebo_share = get_package_share_directory("gazebo_ros")

    model = LaunchConfiguration("model")
    controllers = os.path.join(sim_share, "config", "pan_ros2_controller.yaml")
    robot_description = ParameterValue(
        Command(['xacro "', model, '" simulation:=true "controllers_file:=', controllers, '"']),
        value_type=str,
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gazebo.launch.py")),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_pan_robot",
        output="screen",
        arguments=[
            "-topic", "robot_description", "-entity", "pan_robot",
            "-x", LaunchConfiguration("spawn_x"),
            "-y", LaunchConfiguration("spawn_y"),
            "-z", LaunchConfiguration("spawn_z"),
            "-Y", LaunchConfiguration("spawn_yaw"),
        ],
    )
    spawner_args = [
        "--controller-manager", "/controller_manager",
        "--controller-manager-timeout", "45",
    ]
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["joint_state_broadcaster", *spawner_args],
    )
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["diff_drive_controller", *spawner_args],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "model",
            default_value=os.path.join(
                description_share, "urdf", "pan_robot", "pan_robot.urdf.xacro"
            ),
        ),
        DeclareLaunchArgument(
            "world", default_value=os.path.join(sim_share, "worlds", "rough_track.world")
        ),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="0.0"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.03"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        start_after_success(spawn_robot, joint_state_spawner, "参考底盘生成失败"),
        start_after_success(joint_state_spawner, diff_drive_spawner, "轮轴状态控制器加载失败"),
        gazebo,
        state_publisher,
        spawn_robot,
    ])
