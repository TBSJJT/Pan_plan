#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""delivery_base 数据模型（纯协议 v2 + 四驱橡胶轮滑移转向 + 在线滑移补偿里程计）。"""

from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class VelocityCommand:
    """车体速度指令（遵循 ROS REP-103：vx 前进为正，wz 左转逆时针为正）。"""

    linear_x: float
    angular_z: float


@dataclass(frozen=True)
class WheelSpeedCommand:
    """左右侧直接目标轮缘线速度指令（m/s，前进为正），供 ASMC 控制器使用。"""

    v_left: float
    v_right: float


@dataclass(frozen=True)
class RawFeedback:
    """STM32 协议 v2 54 字节遥测帧解码结果。"""

    seq: int
    stm32_time_ms: int
    encoder_cum: Tuple[int, int, int, int]        # (LF, RF, LB, RB) 累计计数，前进为正
    target_c5ms_x100: Tuple[int, int, int, int]   # (LF, RF, LB, RB) 目标速度 count/5ms * 100
    acceleration_raw: Tuple[int, int, int]        # (ax, ay, az) LSB (4096 LSB/g)
    gyroscope_raw: Tuple[int, int, int]           # (gx, gy, gz) 零偏校正后 LSB (131 LSB/dps)
    yaw: float                                    # STM32 Mahony 航向角 [rad]
    battery_v: float                              # 电池电压 [V]
    status_flags: int                             # bit0=calib_ok, bit1=stationary, bit2=cmd_active, bit3=wheel_mode


@dataclass(frozen=True)
class WheelKinematicsSample:
    """四轮累计转角、角速度、线速度及滑移转向正解。"""

    positions_rad: Tuple[float, float, float, float]
    velocities_radps: Tuple[float, float, float, float]
    velocities_mps: Tuple[float, float, float, float]
    target_radps: Tuple[float, float, float, float]
    v_left_mps: float
    v_right_mps: float
    linear_x_wheel: float
    angular_z_wheel: float


@dataclass(frozen=True)
class ImuSample:
    """国际单位制 IMU 数据。"""

    acceleration: Tuple[float, float, float]  # m/s^2
    gyroscope: Tuple[float, float, float]     # rad/s
    yaw_rad: float                            # rad
    yaw_rate_before_deadband: float           # rad/s
    yaw_rate: float                           # 死区过滤后 Z 轴角速度 rad/s


@dataclass(frozen=True)
class SlipEstimate:
    """来自 /slip_est 的在线滑移参数 (s_r, s_l, beta_rad)。"""

    s_r: float = 0.0
    s_l: float = 0.0
    beta_rad: float = 0.0
    stamp_sec: float = 0.0


@dataclass(frozen=True)
class OdometrySample:
    """二维里程计状态（支持纯轮速+IMU 与滑移补偿两种模式）。"""

    x: float
    y: float
    yaw: float
    linear_x: float
    linear_y: float
    angular_z: float
    yaw_source: str = "STM32_YAW"
