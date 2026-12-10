#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Scale-independent dimensionless physical feature extractor & left-right mirror augmentation.

Shared verbatim between:
  - Phase 3: Offline PyTorch training (NARX baseline & IMU-residual GRU)
  - Phase 4: RK3588 online ONNX Runtime inference (slip_estimator_node)
  - Phase 5: Zero-shot / Few-shot outdoor larger-chassis migration (only track_width_m changes!)
"""

from typing import Tuple

import numpy as np

GRAVITY = 9.80665

NARX_FEATURE_NAMES = ("vr_norm", "vl_norm", "dvr_norm", "dvl_norm")
GRU_FEATURE_NAMES = (
    "vr_norm",
    "vl_norm",
    "diff_lr",
    "diff_fr_l",
    "diff_fr_r",
    "res_ax",
    "res_wz",
    "ay_norm",
    "wz_norm",
    "dwz_norm",
)
TARGET_NAMES = ("s_r", "s_l", "beta_rad")


def froude_scales(track_width_m: float) -> Tuple[float, float, float]:
    """
    Characteristic Froude velocity, yaw rate, and yaw acceleration scales for scale-invariant features.
      v_0   = sqrt(g * 2b)
      w_0   = sqrt(g / 2b)
      dw_0  = g / 2b
    """
    B = max(0.05, float(track_width_m))
    v0 = float(np.sqrt(GRAVITY * B))
    w0 = float(np.sqrt(GRAVITY / B))
    dw0 = float(GRAVITY / B)
    return v0, w0, dw0


def compute_dimensionless_features(
    v_lf: np.ndarray,
    v_rf: np.ndarray,
    v_lb: np.ndarray,
    v_rb: np.ndarray,
    ax_imu: np.ndarray,
    ay_imu: np.ndarray,
    wz_imu: np.ndarray,
    dt: float,
    track_width_m: float = 0.266,
    skid_chi: float = 1.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Compute both:
      - u_narx [T, 4] : dimensionless wheel speeds & accelerations for Korayem NARX baseline
      - x_gru  [T, 10]: dimensionless wheel + IMU physical residual features for cross-scale GRU
    """
    v0, w0, dw0 = froude_scales(track_width_m)
    v_eps = 0.05 * v0  # soft denominator floor (~0.08 m/s for indoor chassis)

    v_l = 0.5 * (v_lf + v_lb)
    v_r = 0.5 * (v_rf + v_rb)
    v_w = 0.5 * (v_r + v_l)
    eff_track = max(0.05, track_width_m * skid_chi)
    w_w = (v_r - v_l) / eff_track

    # Causal first-order differences (matching online real-time deployment without future lookahead!)
    dv_r = np.zeros_like(v_r)
    dv_l = np.zeros_like(v_l)
    dv_w = np.zeros_like(v_w)
    dwz = np.zeros_like(wz_imu)
    if len(v_r) > 1:
        dv_r[1:] = np.diff(v_r) / dt
        dv_l[1:] = np.diff(v_l) / dt
        dv_w[1:] = np.diff(v_w) / dt
        dwz[1:] = np.diff(wz_imu) / dt

    # Clip extreme single-frame differentiation spikes
    dv_r = np.clip(dv_r, -15.0, 15.0)
    dv_l = np.clip(dv_l, -15.0, 15.0)
    dv_w = np.clip(dv_w, -15.0, 15.0)
    dwz = np.clip(dwz, -40.0, 40.0)

    vr_norm = v_r / v0
    vl_norm = v_l / v0
    dvr_norm = dv_r / GRAVITY
    dvl_norm = dv_l / GRAVITY

    diff_lr = (v_r - v_l) / np.maximum(np.abs(v_r) + np.abs(v_l), v_eps)
    diff_fr_l = (v_lf - v_lb) / np.maximum(np.abs(v_l), v_eps)
    diff_fr_r = (v_rf - v_rb) / np.maximum(np.abs(v_r), v_eps)

    res_ax = (dv_w - ax_imu) / GRAVITY
    res_wz = (w_w - wz_imu) / w0
    ay_norm = ay_imu / GRAVITY
    wz_norm = wz_imu / w0
    dwz_norm = dwz / dw0

    u_narx = np.stack([vr_norm, vl_norm, dvr_norm, dvl_norm], axis=-1).astype(np.float32)
    x_gru = np.stack(
        [
            vr_norm,
            vl_norm,
            diff_lr,
            diff_fr_l,
            diff_fr_r,
            res_ax,
            res_wz,
            ay_norm,
            wz_norm,
            dwz_norm,
        ],
        axis=-1,
    ).astype(np.float32)
    return u_narx, x_gru


def mirror_augment(
    u_narx: np.ndarray, x_gru: np.ndarray, y: np.ndarray
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Exact physical left-right mirror symmetry augmentation:
      L <-> R wheels & slips, negate yaw/lateral terms (diff_lr, res_wz, ay, wz, dwz, beta).
    Works on both [T, D] and [N, T, D] arrays.
    """
    u_m = u_narx.copy()
    u_m[..., 0], u_m[..., 1] = u_narx[..., 1], u_narx[..., 0]
    u_m[..., 2], u_m[..., 3] = u_narx[..., 3], u_narx[..., 2]

    x_m = x_gru.copy()
    x_m[..., 0], x_m[..., 1] = x_gru[..., 1], x_gru[..., 0]
    x_m[..., 2] = -x_gru[..., 2]
    x_m[..., 3], x_m[..., 4] = x_gru[..., 4], x_gru[..., 3]
    x_m[..., 5] = x_gru[..., 5]
    x_m[..., 6] = -x_gru[..., 6]
    x_m[..., 7] = -x_gru[..., 7]
    x_m[..., 8] = -x_gru[..., 8]
    x_m[..., 9] = -x_gru[..., 9]

    y_m = y.copy()
    y_m[..., 0], y_m[..., 1] = y[..., 1], y[..., 0]
    y_m[..., 2] = -y[..., 2]
    return u_m, x_m, y_m
