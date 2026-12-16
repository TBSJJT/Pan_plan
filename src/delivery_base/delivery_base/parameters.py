#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""delivery_base ROS2 节点配置参数与合法性校验。"""

from dataclasses import dataclass
import math
from typing import Any, Dict

from rclpy.node import Node


@dataclass(frozen=True)
class BridgeConfig:
    """STM32BridgeNode 的不可变配置集合。"""

    # 串口参数
    port: str = "/dev/ttyUSB0"
    baud: int = 230400

    # 话题名称（完全保持原 ROS2_STUDY 建图/导航话题契约，并新增滑移与四轮话题）
    cmd_vel_topic: str = "/cmd_vel"
    cmd_wheel_topic: str = "/cmd_wheel_speeds"
    odom_topic: str = "/odom"
    odom_raw_topic: str = "/odom/raw"
    imu_topic: str = "/imu/data_raw"
    imu_compat_topic: str = "/imu/data"
    wheel_states_topic: str = "/wheel_states"
    slip_est_topic: str = "/slip_est"
    battery_topic: str = "/chassis/battery"

    # TF 坐标系（严格对齐 delivery_description -> base_footprint -> base_link -> laser_link）
    odom_frame: str = "odom"
    base_frame: str = "base_footprint"
    imu_frame: str = "imu_link"
    publish_odom_tf: bool = True

    # 周期与超时
    tx_rate: float = 50.0
    cmd_timeout: float = 0.3
    feedback_timeout: float = 0.5
    reconnect_period: float = 1.0
    startup_delay: float = 0.2
    startup_stop_frames: int = 5

    # 尺度无关几何参数（100 mm 橡胶胎四驱滑移转向，迁移室外大车时只改 YAML）
    encoder_ppr: float = 1560.0
    wheel_radius_m: float = 0.04918
    track_width_m: float = 0.250
    wheelbase_m: float = 0.205
    skid_steer_chi: float = 1.612
    vel_diff_window_frames: int = 3

    # 速度限幅
    max_linear_x: float = 1.2
    max_angular_z: float = 4.0

    # ICM20602 量程与 Z 轴修正
    accel_lsb_per_g: float = 4096.0
    gyro_lsb_per_dps: float = 131.0
    use_imu_wz_for_twist: bool = True
    imu_z_sign: float = 1.0
    gyro_z_offset_radps: float = 0.0
    gyro_z_deadband: float = 0.01

    # 滑移补偿里程计开关
    use_slip_compensation_in_odom: bool = False
    slip_timeout: float = 0.25

    # 诊断日志
    status_period: float = 1.0
    print_imu_raw: bool = False
    debug_tx: bool = False
    debug_rx: bool = False

    @classmethod
    def from_node(cls, node: Node) -> "BridgeConfig":
        defaults = cls()
        values: Dict[str, Any] = {}
        for field_name, default_val in defaults.__dict__.items():
            values[field_name] = node.declare_parameter(field_name, default_val).value

        config = cls(
            port=str(values["port"]),
            baud=int(values["baud"]),
            cmd_vel_topic=str(values["cmd_vel_topic"]),
            cmd_wheel_topic=str(values["cmd_wheel_topic"]),
            odom_topic=str(values["odom_topic"]),
            odom_raw_topic=str(values["odom_raw_topic"]),
            imu_topic=str(values["imu_topic"]),
            imu_compat_topic=str(values["imu_compat_topic"]),
            wheel_states_topic=str(values["wheel_states_topic"]),
            slip_est_topic=str(values["slip_est_topic"]),
            battery_topic=str(values["battery_topic"]),
            odom_frame=str(values["odom_frame"]),
            base_frame=str(values["base_frame"]),
            imu_frame=str(values["imu_frame"]),
            publish_odom_tf=bool(values["publish_odom_tf"]),
            tx_rate=float(values["tx_rate"]),
            cmd_timeout=float(values["cmd_timeout"]),
            feedback_timeout=float(values["feedback_timeout"]),
            reconnect_period=float(values["reconnect_period"]),
            startup_delay=float(values["startup_delay"]),
            startup_stop_frames=int(values["startup_stop_frames"]),
            encoder_ppr=float(values["encoder_ppr"]),
            wheel_radius_m=float(values["wheel_radius_m"]),
            track_width_m=float(values["track_width_m"]),
            wheelbase_m=float(values["wheelbase_m"]),
            skid_steer_chi=float(values["skid_steer_chi"]),
            vel_diff_window_frames=int(values["vel_diff_window_frames"]),
            max_linear_x=float(values["max_linear_x"]),
            max_angular_z=float(values["max_angular_z"]),
            accel_lsb_per_g=float(values["accel_lsb_per_g"]),
            gyro_lsb_per_dps=float(values["gyro_lsb_per_dps"]),
            use_imu_wz_for_twist=bool(values["use_imu_wz_for_twist"]),
            imu_z_sign=float(values["imu_z_sign"]),
            gyro_z_offset_radps=float(values["gyro_z_offset_radps"]),
            gyro_z_deadband=float(values["gyro_z_deadband"]),
            use_slip_compensation_in_odom=bool(values["use_slip_compensation_in_odom"]),
            slip_timeout=float(values["slip_timeout"]),
            status_period=float(values["status_period"]),
            print_imu_raw=bool(values["print_imu_raw"]),
            debug_tx=bool(values["debug_tx"]),
            debug_rx=bool(values["debug_rx"]),
        )
        config.validate()
        return config

    def validate(self) -> None:
        if not self.port.strip():
            raise ValueError("port must not be empty")

        positive_fields = {
            "baud": self.baud,
            "tx_rate": self.tx_rate,
            "cmd_timeout": self.cmd_timeout,
            "feedback_timeout": self.feedback_timeout,
            "reconnect_period": self.reconnect_period,
            "encoder_ppr": self.encoder_ppr,
            "wheel_radius_m": self.wheel_radius_m,
            "track_width_m": self.track_width_m,
            "wheelbase_m": self.wheelbase_m,
            "skid_steer_chi": self.skid_steer_chi,
            "vel_diff_window_frames": self.vel_diff_window_frames,
            "max_linear_x": self.max_linear_x,
            "max_angular_z": self.max_angular_z,
            "accel_lsb_per_g": self.accel_lsb_per_g,
            "gyro_lsb_per_dps": self.gyro_lsb_per_dps,
            "slip_timeout": self.slip_timeout,
            "status_period": self.status_period,
        }
        for name, val in positive_fields.items():
            if not math.isfinite(val) or val <= 0:
                raise ValueError(f"{name} must be positive and finite, got {val}")

        if self.startup_delay < 0 or not math.isfinite(self.startup_delay):
            raise ValueError(f"startup_delay must be >= 0, got {self.startup_delay}")
        if self.startup_stop_frames < 0:
            raise ValueError(f"startup_stop_frames must be >= 0, got {self.startup_stop_frames}")
        if self.gyro_z_deadband < 0 or not math.isfinite(self.gyro_z_deadband):
            raise ValueError(f"gyro_z_deadband must be >= 0, got {self.gyro_z_deadband}")
        if self.imu_z_sign == 0 or not math.isfinite(self.imu_z_sign):
            raise ValueError(f"imu_z_sign must be non-zero, got {self.imu_z_sign}")
