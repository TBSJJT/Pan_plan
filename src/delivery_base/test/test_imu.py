#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ImuConverter 单位换算与 Z 轴死区测试。"""

import math

from delivery_base.imu import GRAVITY, ImuConverter
from delivery_base.models import RawFeedback


def test_imu_converter_si_and_deadband():
    conv = ImuConverter(
        acceleration_lsb_per_g=4096.0,
        gyroscope_lsb_per_dps=131.0,
        z_sign=1.0,
        z_offset_radps=0.0,
        z_deadband=0.02,
    )
    fb = RawFeedback(
        seq=1,
        stm32_time_ms=100,
        encoder_cum=(0, 0, 0, 0),
        target_c5ms_x100=(0, 0, 0, 0),
        acceleration_raw=(0, 0, 4096),
        gyroscope_raw=(0, 0, 131),
        yaw=math.radians(30.0),
        battery_v=12.0,
        status_flags=1,
    )
    s = conv.convert(fb)
    assert math.isclose(s.acceleration[2], GRAVITY, rel_tol=1e-6)
    assert math.isclose(s.gyroscope[2], math.radians(1.0), rel_tol=1e-6)
    # 1 deg/s = 0.01745 rad/s < 0.02 deadband -> 0.0
    assert s.yaw_rate == 0.0

    fb_fast = RawFeedback(**{**fb.__dict__, "gyroscope_raw": (0, 0, 1310)})
    s2 = conv.convert(fb_fast)
    assert math.isclose(s2.yaw_rate, math.radians(10.0), rel_tol=1e-6)
