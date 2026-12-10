#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ICM20602 原始 LSB 计数 -> ROS 国际单位制 (m/s^2, rad/s, rad) 转换器。"""

import math

from delivery_base.models import ImuSample, RawFeedback

GRAVITY = 9.80665


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class ImuConverter:
    """将 ICM20602 原始数据转换为 SI 单位并执行 Z 轴极性、零偏与死区处理。"""

    def __init__(
        self,
        acceleration_lsb_per_g: float = 4096.0,
        gyroscope_lsb_per_dps: float = 131.0,
        z_sign: float = 1.0,
        z_offset_radps: float = 0.0,
        z_deadband: float = 0.01,
    ) -> None:
        self.acceleration_lsb_per_g = acceleration_lsb_per_g
        self.gyroscope_lsb_per_dps = gyroscope_lsb_per_dps
        self.z_sign = -1.0 if z_sign < 0.0 else 1.0
        self.z_offset_radps = z_offset_radps
        self.z_deadband = z_deadband

    def convert(self, feedback: RawFeedback) -> ImuSample:
        acceleration = tuple(
            raw / self.acceleration_lsb_per_g * GRAVITY
            for raw in feedback.acceleration_raw
        )
        gyroscope = tuple(
            math.radians(raw / self.gyroscope_lsb_per_dps)
            for raw in feedback.gyroscope_raw
        )
        yaw_rate_before_deadband = self.z_sign * gyroscope[2] - self.z_offset_radps
        yaw_rate = (
            0.0
            if abs(yaw_rate_before_deadband) < self.z_deadband
            else yaw_rate_before_deadband
        )
        yaw_rad = _normalize_angle(self.z_sign * feedback.yaw)

        return ImuSample(
            acceleration=acceleration,  # type: ignore[arg-type]
            gyroscope=gyroscope,        # type: ignore[arg-type]
            yaw_rad=yaw_rad,
            yaw_rate_before_deadband=yaw_rate_before_deadband,
            yaw_rate=yaw_rate,
        )
