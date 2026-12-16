#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Scale-independent dimensionless physical feature extractor & left-right mirror augmentation.

Shared verbatim between:
  - Phase 3: Offline PyTorch training (NARX baseline & IMU-residual GRU)
  - Phase 4: RK3588 online ONNX Runtime inference (slip_estimator_node)
  - Phase 5: Zero-shot / Few-shot outdoor larger-chassis migration (only track_width_m changes!)

【中文说明】
本文件是训练与部署共享的“特征工程”核心：
  1. 把原始物理量（轮速 m/s、加速度 m/s^2、角速度 rad/s）用 Froude 相似准则
     无量纲化，使小车(轮距 0.266 m)上训练的模型可以迁移到大车(轮距 0.65 m)。
  2. 提供左右镜像数据增强（物理上严格对称），训练样本数量翻倍。
注意：slip_estimator/inference.py 中有一份逐行等价的在线实现，二者必须保持一致，
否则会出现“训练/部署特征不一致”(train-serve skew)。
"""

from typing import Tuple

import numpy as np

GRAVITY = 9.80665

# NARX 基线只用轮速信息（4 维）：左右侧平均轮速 + 左右侧轮加速度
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
# 回归目标：右侧纵向滑移率 s_r、左侧纵向滑移率 s_l、车体侧偏角 beta（弧度）
TARGET_NAMES = ("s_r", "s_l", "beta_rad")


def froude_scales(track_width_m: float) -> Tuple[float, float, float]:
    """
    Characteristic Froude velocity, yaw rate, and yaw acceleration scales for scale-invariant features.
      v_0   = sqrt(g * 2b)
      w_0   = sqrt(g / 2b)
      dw_0  = g / 2b
    """
    # B = 2b 为轮距（左右轮中心距离），作为车辆的特征长度。
    # Froude 数 Fr = v^2/(g*L)：几何相似的两台车在相同 Fr 下动力学行为相似，
    # 因此用 v0/w0/dw0 去除各物理量后，大车/小车的特征分布可以对齐。
    # 例：室内 B=0.266 -> v0≈1.62 m/s, w0≈6.07 rad/s；室外 B=0.65 -> v0≈2.52 m/s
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
    # 作为比值分母的下限，防止低速时 (a-b)/|a| 这类相对差分爆炸
    v_eps = 0.05 * v0  # soft denominator floor (~0.08 m/s for indoor chassis)

    # ---- 轮式里程计运动学（差速/滑移转向模型）----
    v_l = 0.5 * (v_lf + v_lb)          # 左侧前后轮平均线速度
    v_r = 0.5 * (v_rf + v_rb)          # 右侧前后轮平均线速度
    v_w = 0.5 * (v_r + v_l)            # 由轮速推算的车体纵向速度
    # skid_chi：滑移转向修正系数(>=1)。四驱滑移转向时有效轮距大于几何轮距
    eff_track = max(0.05, track_width_m * skid_chi)
    w_w = (v_r - v_l) / eff_track      # 由轮速推算的横摆角速度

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

    # ---- 无量纲化：速度/v0，加速度/g，角速度/w0，角加速度/dw0 ----
    vr_norm = v_r / v0
    vl_norm = v_l / v0
    dvr_norm = dv_r / GRAVITY
    dvl_norm = dv_l / GRAVITY

    # 左右轮速不对称度（转向强度），范围约 [-1, 1]
    diff_lr = (v_r - v_l) / np.maximum(np.abs(v_r) + np.abs(v_l), v_eps)
    # 同侧前后轮速差的相对值：前后轮打滑程度不同时会非零（单轮打滑的直接线索）
    diff_fr_l = (v_lf - v_lb) / np.maximum(np.abs(v_l), v_eps)
    diff_fr_r = (v_rf - v_rb) / np.maximum(np.abs(v_r), v_eps)

    # ★ 物理残差特征（本方法的核心）：
    #   不打滑时，轮速微分 ≈ IMU 纵向加速度，轮速推算横摆角速度 ≈ 陀螺仪 wz；
    #   一旦打滑，轮子“转得多、车走得少”，二者出现偏差，残差直接反映滑移。
    res_ax = (dv_w - ax_imu) / GRAVITY   # 纵向加速度残差（轮速 vs IMU）
    res_wz = (w_w - wz_imu) / w0         # 横摆角速度残差（轮速 vs 陀螺仪）
    ay_norm = ay_imu / GRAVITY           # 侧向加速度（与侧偏角 beta 相关）
    wz_norm = wz_imu / w0                # 真实横摆角速度
    dwz_norm = dwz / dw0                 # 横摆角加速度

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
    # 镜像增强的物理含义：把车“照镜子”，左转变右转。
    #   - 左右成对的量互换（vr<->vl、左右前后差、s_r<->s_l）
    #   - 带方向符号的横向/横摆量取反（diff_lr、res_wz、ay、wz、dwz、beta）
    #   - 纵向量不变（res_ax）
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
