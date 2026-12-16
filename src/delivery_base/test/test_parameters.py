#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BridgeConfig 参数校验测试。"""

import pytest

from delivery_base.parameters import BridgeConfig


@pytest.mark.parametrize(
    "overrides,expected_substr",
    [
        ({"port": "  "}, "port"),
        ({"baud": 0}, "baud"),
        ({"wheel_radius_m": -0.05}, "wheel_radius_m"),
        ({"encoder_ppr": 0.0}, "encoder_ppr"),
        ({"imu_z_sign": 0.0}, "imu_z_sign"),
        ({"startup_delay": -0.1}, "startup_delay"),
    ],
)
def test_bridge_config_validation_errors(overrides, expected_substr):
    cfg = BridgeConfig(**overrides)
    with pytest.raises(ValueError, match=expected_substr):
        cfg.validate()


def test_bridge_config_defaults_valid():
    cfg = BridgeConfig()
    cfg.validate()
    assert cfg.baud == 230400
    assert cfg.base_frame == "base_footprint"
    assert cfg.wheel_radius_m == 0.04918
    assert cfg.track_width_m == 0.250
    assert cfg.wheelbase_m == 0.205
    assert cfg.skid_steer_chi == 1.612
