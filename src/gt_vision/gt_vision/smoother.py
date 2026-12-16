#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS-independent 3D-to-ground-plane projection and Savitzky-Golay local polynomial
velocity differentiator for overhead AprilTag pose tracking.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple

import numpy as np


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to 3x3 rotation matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return np.eye(3, dtype=float)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def rot_matrix_to_planar_xy_yaw(
    t_cam_tag: Tuple[float, float, float],
    q_cam_tag: Tuple[float, float, float, float],
    tag_yaw_offset_rad: float = 0.0,
    tag_x_m: float = 0.0,
    tag_y_m: float = 0.0,
) -> Tuple[float, float, float]:
    """
    Project overhead camera-frame tag pose (X right, Y down, Z forward-to-floor)
    into a right-handed ground plane frame (X_g = X_cam, Y_g = -Y_cam, Z_g = up).
    """
    # Ground plane coordinate transform from OpenCV camera optical frame:
    #   x_ground =  x_cam
    #   y_ground = -y_cam
    #   z_ground = -z_cam (upward)
    R_ground_cam = np.array(
        [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=float
    )
    R_cam_tag = quat_to_rot_matrix(*q_cam_tag)
    R_ground_tag = R_ground_cam @ R_cam_tag

    x_g = float(t_cam_tag[0])
    y_g = float(-t_cam_tag[1])
    # Heading of tag +X axis projected onto ground plane
    yaw_g = math.atan2(float(R_ground_tag[1, 0]), float(R_ground_tag[0, 0]))
    yaw_g = normalize_angle(yaw_g + tag_yaw_offset_rad)
    c, s = math.cos(yaw_g), math.sin(yaw_g)
    return x_g - c * tag_x_m + s * tag_y_m, y_g - s * tag_x_m - c * tag_y_m, yaw_g


@dataclass(frozen=True)
class GroundTruthSample:
    """Smoothed ground-truth pose & body-frame twist."""

    stamp_sec: float
    x: float
    y: float
    yaw: float
    vx_world: float
    vy_world: float
    vx_body: float
    vy_body: float
    wz: float


class SavitzkyGolayPoseDifferentiator:
    """
    Irregular-timestamp polynomial Savitzky-Golay smoother & differentiator.

    Unlike fixed-step SciPy savgol_coeffs, USB cameras can have +/-3 ms frame jitter or
    occasional dropped frames. Fitting a local degree-p polynomial directly on actual
    timestamps (t - t_now) over the last W samples handles irregular dt & dropped frames
    without amplifying quantization noise.
    """

    def __init__(
        self,
        window_size: int = 11,
        vel_ema_alpha: float = 0.55,
        poly_order: int = 2,
        max_gap_sec: float = 0.35,
        auto_zero_origin: bool = True,
    ) -> None:
        self.window_size = max(3, int(window_size))
        self.poly_order = max(1, min(int(poly_order), self.window_size - 1))
        self.max_gap_sec = float(max_gap_sec)
        self.auto_zero_origin = bool(auto_zero_origin)
        self.vel_ema_alpha = max(0.05, min(1.0, float(vel_ema_alpha)))
        self._vel_ema = None

        self._origin: Optional[Tuple[float, float, float]] = None
        self._buf: Deque[Tuple[float, float, float, float]] = deque(maxlen=self.window_size)
        self._last_unwrapped_yaw: Optional[float] = None

    def reset_origin(self) -> None:
        self._origin = None
        self._buf.clear()
        self._last_unwrapped_yaw = None
        self._vel_ema = None

    def _to_world(self, x_raw: float, y_raw: float, yaw_raw: float) -> Tuple[float, float, float]:
        if not self.auto_zero_origin:
            return x_raw, y_raw, yaw_raw
        if self._origin is None:
            self._origin = (x_raw, y_raw, yaw_raw)
        ox, oy, oyaw = self._origin
        dx = x_raw - ox
        dy = y_raw - oy
        c = math.cos(-oyaw)
        s = math.sin(-oyaw)
        xw = c * dx - s * dy
        yw = s * dx + c * dy
        yaww = normalize_angle(yaw_raw - oyaw)
        return xw, yw, yaww

    def update(self, stamp_sec: float, x_raw: float, y_raw: float, yaw_raw: float) -> GroundTruthSample:
        xw, yw, yaww = self._to_world(x_raw, y_raw, yaw_raw)

        # Reset window on large occlusion gap to avoid wild derivative spikes
        if self._buf and (stamp_sec - self._buf[-1][0]) > self.max_gap_sec:
            self._buf.clear()
            self._last_unwrapped_yaw = None
            self._vel_ema = None

        # Reject duplicate or non-monotonic timestamps
        if self._buf and stamp_sec <= self._buf[-1][0] + 1e-6:
            return self._latest

        if self._last_unwrapped_yaw is None:
            yaw_unwrapped = yaww
        else:
            dyaw = normalize_angle(yaww - normalize_angle(self._last_unwrapped_yaw))
            yaw_unwrapped = self._last_unwrapped_yaw + dyaw
        self._last_unwrapped_yaw = yaw_unwrapped

        self._buf.append((stamp_sec, xw, yw, yaw_unwrapped))
        self._latest = self._estimate_current()
        return self._latest

    def _estimate_current(self) -> GroundTruthSample:
        t_now, x_last, y_last, yaw_last = self._buf[-1]
        n = len(self._buf)
        if n < 2:
            return GroundTruthSample(t_now, x_last, y_last, normalize_angle(yaw_last), 0.0, 0.0, 0.0, 0.0, 0.0)

        data = np.asarray(self._buf, dtype=float)
        tau = data[:, 0] - t_now  # tau[-1] == 0.0
        deg = min(self.poly_order, n - 1)

        # Vandermonde design matrix: y(tau) = c0 + c1*tau + c2*tau^2 + ...
        # At tau = 0: smoothed value = c0, smoothed derivative = c1
        V = np.vander(tau, N=deg + 1, increasing=True)
        # Solve least-squares simultaneously for [x, y, yaw]
        coeffs, *_ = np.linalg.lstsq(V, data[:, 1:4], rcond=None)

        x_s, y_s, yaw_s_unwrapped = float(coeffs[0, 0]), float(coeffs[0, 1]), float(coeffs[0, 2])
        vx_w_raw, vy_w_raw, wz_raw = float(coeffs[1, 0]), float(coeffs[1, 1]), float(coeffs[1, 2])
        if self._vel_ema is None:
            self._vel_ema = (vx_w_raw, vy_w_raw, wz_raw)
        else:
            a = self.vel_ema_alpha
            self._vel_ema = (
                a * vx_w_raw + (1.0 - a) * self._vel_ema[0],
                a * vy_w_raw + (1.0 - a) * self._vel_ema[1],
                a * wz_raw + (1.0 - a) * self._vel_ema[2],
            )
        vx_w, vy_w, wz = self._vel_ema
        yaw_s = normalize_angle(yaw_s_unwrapped)

        # Rotate world velocity into robot body frame (X forward, Y left)
        c = math.cos(yaw_s)
        s = math.sin(yaw_s)
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        return GroundTruthSample(
            stamp_sec=t_now,
            x=x_s,
            y=y_s,
            yaw=yaw_s,
            vx_world=vx_w,
            vy_world=vy_w,
            vx_body=vx_b,
            vy_body=vy_b,
            wz=wz,
        )
