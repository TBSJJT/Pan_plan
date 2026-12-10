#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""四驱橡胶轮滑移转向测速与双里程计（无补偿 vs 滑移补偿）单元测试。"""

import math

from delivery_base.imu import ImuConverter
from delivery_base.models import RawFeedback, SlipEstimate
from delivery_base.odometry import (
    OdometryIntegrator,
    Stm32ClockSync,
    WheelSpeedDifferentiator,
)


def test_wheel_differentiator_and_slip_odometry():
    diff = WheelSpeedDifferentiator(
        encoder_ppr=1560.0,
        wheel_radius_m=0.050,
        half_track_m=0.133,
        skid_chi=1.0,
        window_frames=3,
    )
    imu_conv = ImuConverter()
    odom_raw = OdometryIntegrator(use_imu_angular_velocity=True)
    odom_comp = OdometryIntegrator(use_imu_angular_velocity=True)
    clock_sync = Stm32ClockSync()

    counts_per_10ms = 0.30 * (1560.0 / (2.0 * math.pi * 0.050)) * 0.010
    slip = SlipEstimate(s_r=0.25, s_l=0.25, beta_rad=0.0, stamp_sec=10.0)

    cum = 0.0
    for k in range(101):
        ic = int(round(cum))
        fb = RawFeedback(
            seq=k,
            stm32_time_ms=1000 + k * 10,
            encoder_cum=(ic, ic, ic, ic),
            target_c5ms_x100=(0, 0, 0, 0),
            acceleration_raw=(0, 0, 4096),
            gyroscope_raw=(0, 0, 0),
            yaw=0.0,
            battery_v=12.1,
            status_flags=5,
        )
        _, dt_sec = clock_sync.map_to_ros_sec(fb.stm32_time_ms, 100.0 + k * 0.010)
        wheels = diff.update(fb)
        imu = imu_conv.convert(fb)
        s_raw = odom_raw.update(wheels, imu, dt_sec, slip=None)
        s_comp = odom_comp.update(wheels, imu, dt_sec, slip=slip)
        cum += counts_per_10ms

    assert math.isclose(wheels.linear_x_wheel, 0.30, rel_tol=0.02)
    assert math.isclose(s_raw.x, 0.30, rel_tol=0.03)
    assert math.isclose(s_comp.x, 0.225, rel_tol=0.03)
