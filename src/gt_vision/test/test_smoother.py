#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for overhead AprilTag projection and Savitzky-Golay velocity differentiator."""

import math
import numpy as np

from gt_vision.smoother import SavitzkyGolayPoseDifferentiator, rot_matrix_to_planar_xy_yaw


def test_sg_differentiator_circle_with_noise():
    # Simulate 30 Hz overhead camera tracking a circle R=0.65m with +/-2 mm vision jitter
    # and realistic sideslip beta = 8 deg
    rng = np.random.default_rng(7)
    R = 0.65
    w = 0.50  # rad/s -> v = 0.325 m/s
    beta_true = math.radians(8.0)

    smoother = SavitzkyGolayPoseDifferentiator(window_size=11, poly_order=2, auto_zero_origin=False)
    err_vx, err_vy, err_wz = [], [], []

    for k in range(150):
        t = k / 30.0 + rng.uniform(-0.002, 0.002)
        x_true = R * math.cos(w * t)
        y_true = R * math.sin(w * t)
        vx_w_true = -R * w * math.sin(w * t)
        vy_w_true = R * w * math.cos(w * t)
        course = math.atan2(vy_w_true, vx_w_true)
        # Heading lags course by sideslip beta
        yaw_true = math.atan2(math.sin(course - beta_true), math.cos(course - beta_true))

        x_meas = x_true + rng.normal(0.0, 0.002)
        y_meas = y_true + rng.normal(0.0, 0.002)
        yaw_meas = yaw_true + rng.normal(0.0, math.radians(0.4))

        s = smoother.update(t, x_meas, y_meas, yaw_meas)
        if k >= 15:
            vx_b_true = R * w * math.cos(beta_true)
            vy_b_true = R * w * math.sin(beta_true)
            err_vx.append(s.vx_body - vx_b_true)
            err_vy.append(s.vy_body - vy_b_true)
            err_wz.append(s.wz - w)

    rmse_vx = float(np.sqrt(np.mean(np.square(err_vx))))
    rmse_vy = float(np.sqrt(np.mean(np.square(err_vy))))
    rmse_wz = float(np.sqrt(np.mean(np.square(err_wz))))
    assert rmse_vx < 0.025, f"vx RMSE too high: {rmse_vx}"
    assert rmse_vy < 0.025, f"vy RMSE too high: {rmse_vy}"
    assert rmse_wz < 0.08, f"wz RMSE too high: {rmse_wz}"


def test_camera_to_ground_projection():
    # Tag flat on floor facing camera: tag +X along camera +X, tag +Y along camera -Y, tag +Z along camera -Z
    # 180 deg rotation around X axis -> q = (1, 0, 0, 0)
    x_g, y_g, yaw_g = rot_matrix_to_planar_xy_yaw((0.3, -0.4, 2.0), (1.0, 0.0, 0.0, 0.0))
    assert math.isclose(x_g, 0.3, abs_tol=1e-6)
    assert math.isclose(y_g, 0.4, abs_tol=1e-6)
    assert math.isclose(yaw_g, 0.0, abs_tol=1e-6)
