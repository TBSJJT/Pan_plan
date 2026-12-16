#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
四驱橡胶轮滑移转向运动学、累计编码器滑动窗口测速、STM32 硬件时钟同步与双里程计积分器。
"""

from collections import deque
import math
from typing import Deque, Optional, Tuple

from delivery_base.slip import MIN_SPEED, MAX_BETA, bounded_gain
from delivery_base.models import (
    ImuSample,
    OdometrySample,
    RawFeedback,
    SlipEstimate,
    WheelKinematicsSample,
)

# 与 delivery_description URDF 中四个车轮关节名称保持一致（便于 robot_state_publisher 同步渲染）
WHEEL_JOINT_NAMES = (
    "LeftFront_wheel_joint",
    "RightFront_wheel_joint",
    "LeftBack_wheel_joint",
    "RightBack_wheel_joint",
)


def normalize_angle(angle: float) -> float:
    """将任意角度归一化到 [-pi, pi)。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_int32_delta(curr: int, prev: int) -> int:
    """带 32 位补码回绕保护的有符号增量。"""
    diff = (curr - prev) & 0xFFFFFFFF
    if diff & 0x80000000:
        diff -= 0x100000000
    return diff


def wrap_uint32_delta(curr: int, prev: int) -> int:
    """无符号 32 位毫秒时间戳增量。"""
    return (curr - prev) & 0xFFFFFFFF


class Stm32ClockSync:
    """将 STM32 硬件毫秒计数映射到无 USB 串口抖动的 ROS 时间戳。"""

    def __init__(self, alpha: float = 0.02, reset_jump_sec: float = 0.5) -> None:
        self.alpha = alpha
        self.reset_jump_sec = reset_jump_sec
        self._last_stm32_ms: Optional[int] = None
        self._unwrapped_stm32_sec: float = 0.0
        self._offset_sec: Optional[float] = None

    def reset(self) -> None:
        self._last_stm32_ms = None
        self._unwrapped_stm32_sec = 0.0
        self._offset_sec = None

    def map_to_ros_sec(self, stm32_ms: int, arrival_ros_sec: float) -> Tuple[float, float]:
        """返回 (映射后的 ROS 时间秒, 本帧硬件采样间隔 dt_sec)。"""
        if self._last_stm32_ms is None:
            self._last_stm32_ms = stm32_ms
            self._unwrapped_stm32_sec = 0.0
            self._offset_sec = arrival_ros_sec
            return arrival_ros_sec, 0.0

        dt_ms = wrap_uint32_delta(stm32_ms, self._last_stm32_ms)
        if dt_ms == 0 or dt_ms > 5000:
            self._last_stm32_ms = stm32_ms
            if dt_ms > 5000:
                self._unwrapped_stm32_sec = 0.0
                self._offset_sec = arrival_ros_sec
                return arrival_ros_sec, 0.0
            return (self._unwrapped_stm32_sec + (self._offset_sec or arrival_ros_sec)), 0.0

        self._last_stm32_ms = stm32_ms
        dt_sec = dt_ms * 1e-3
        self._unwrapped_stm32_sec += dt_sec

        measured_offset = arrival_ros_sec - self._unwrapped_stm32_sec
        if self._offset_sec is None or abs(measured_offset - self._offset_sec) > self.reset_jump_sec:
            self._offset_sec = measured_offset
        else:
            gain = 0.15 if measured_offset < self._offset_sec else self.alpha
            self._offset_sec += gain * (measured_offset - self._offset_sec)

        mapped_sec = self._unwrapped_stm32_sec + self._offset_sec
        if mapped_sec > arrival_ros_sec:
            self._offset_sec = measured_offset
            mapped_sec = arrival_ros_sec

        return mapped_sec, dt_sec


class WheelSpeedDifferentiator:
    """基于累计编码器计数和硬件 dt 的滑动窗口四轮测速器（消除 5 ms 单周期量化噪声）。"""

    def __init__(
        self,
        encoder_ppr: float = 1560.0,
        wheel_radius_m: float = 0.04918,
        half_track_m: float = 0.125,
        skid_chi: float = 1.612,
        window_frames: int = 3,
    ) -> None:
        self.encoder_ppr = encoder_ppr
        self.wheel_radius_m = wheel_radius_m
        self.half_track_m = half_track_m
        self.skid_chi = skid_chi
        self.window_frames = max(1, int(window_frames))
        self._rad_per_count = (2.0 * math.pi) / self.encoder_ppr
        self._history: Deque[Tuple[int, Tuple[int, int, int, int]]] = deque(
            maxlen=self.window_frames + 1
        )

    def reset(self) -> None:
        self._history.clear()

    @property
    def eff_half_track_m(self) -> float:
        return self.half_track_m * self.skid_chi

    def update(self, feedback: RawFeedback) -> WheelKinematicsSample:
        positions_rad = tuple(c * self._rad_per_count for c in feedback.encoder_cum)
        target_radps = tuple(
            (t / 100.0 / 0.005) * self._rad_per_count for t in feedback.target_c5ms_x100
        )

        if self._history:
            dt_latest = wrap_uint32_delta(feedback.stm32_time_ms, self._history[-1][0])
            if dt_latest > 1000:
                self._history.clear()

        self._history.append((feedback.stm32_time_ms, feedback.encoder_cum))

        if len(self._history) >= 2:
            t_old, cum_old = self._history[0]
            dt_ms = wrap_uint32_delta(feedback.stm32_time_ms, t_old)
            if dt_ms > 0:
                dt_sec = dt_ms * 1e-3
                vel_radps = tuple(
                    (wrap_int32_delta(c_now, c_old) * self._rad_per_count) / dt_sec
                    for c_now, c_old in zip(feedback.encoder_cum, cum_old)
                )
            else:
                vel_radps = (0.0, 0.0, 0.0, 0.0)
        else:
            vel_radps = (0.0, 0.0, 0.0, 0.0)

        vel_mps = tuple(w * self.wheel_radius_m for w in vel_radps)
        v_left = 0.5 * (vel_mps[0] + vel_mps[2])
        v_right = 0.5 * (vel_mps[1] + vel_mps[3])
        linear_x = 0.5 * (v_right + v_left)
        angular_z = (v_right - v_left) / (2.0 * self.eff_half_track_m)

        return WheelKinematicsSample(
            positions_rad=positions_rad,  # type: ignore[arg-type]
            velocities_radps=vel_radps,   # type: ignore[arg-type]
            velocities_mps=vel_mps,       # type: ignore[arg-type]
            target_radps=target_radps,    # type: ignore[arg-type]
            v_left_mps=v_left,
            v_right_mps=v_right,
            linear_x_wheel=linear_x,
            angular_z_wheel=angular_z,
        )


class OdometryIntegrator:
    """
    四驱橡胶轮滑移转向二维中点法里程计积分器：
      - 无滑移补偿（slip=None）：v_x = (v_R + v_L) / 2, v_y = 0
      - 接入 /slip_est (s_r, s_l, beta) 后：
          v_R/L_true = v_R/L * bounded_gain(v_R/L, s_R/L)
          v_x      = 0.5 * (v_R_true + v_L_true)
          v_y      = v_x * tan(beta)
    航向直接采用 STM32 Mahony 绝对航向角（无二次积分累积漂移）。
    """

    def __init__(
        self,
        use_imu_angular_velocity: bool = True,
        max_interval: float = 0.5,
        track_width_m: float = 0.250,
    ) -> None:
        self.use_imu_angular_velocity = use_imu_angular_velocity
        self.max_interval = max_interval
        self.track_width_m = track_width_m
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._initialized = False

    def reset_time(self) -> None:
        self._initialized = False

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._initialized = False

    def update(
        self,
        wheels: WheelKinematicsSample,
        imu: ImuSample,
        dt_sec: float,
        slip: Optional[SlipEstimate] = None,
    ) -> OdometrySample:
        if slip is not None:
            beta = max(-MAX_BETA, min(MAX_BETA, slip.beta_rad))
            vr_true = wheels.v_right_mps * bounded_gain(wheels.v_right_mps, slip.s_r)
            vl_true = wheels.v_left_mps * bounded_gain(wheels.v_left_mps, slip.s_l)
            vx_body = 0.5 * (vr_true + vl_true)
            vy_body = vx_body * math.tan(beta) if abs(vx_body) >= MIN_SPEED else 0.0
        else:
            vx_body = wheels.linear_x_wheel
            vy_body = 0.0

        angular_z = imu.yaw_rate if self.use_imu_angular_velocity else wheels.angular_z_wheel

        if slip is not None and not self.use_imu_angular_velocity:
            angular_z = (vr_true - vl_true) / self.track_width_m

        if not self._initialized:
            self.yaw = imu.yaw_rad
            self._initialized = True
            return OdometrySample(
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                linear_x=vx_body,
                linear_y=vy_body,
                angular_z=angular_z,
                yaw_source="STM32_YAW",
            )

        if 0.0 < dt_sec <= self.max_interval:
            yaw_delta = normalize_angle(imu.yaw_rad - self.yaw)
            middle_yaw = normalize_angle(self.yaw + 0.5 * yaw_delta)

            world_vx = vx_body * math.cos(middle_yaw) - vy_body * math.sin(middle_yaw)
            world_vy = vx_body * math.sin(middle_yaw) + vy_body * math.cos(middle_yaw)
            self.x += world_vx * dt_sec
            self.y += world_vy * dt_sec

        self.yaw = imu.yaw_rad

        return OdometrySample(
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            linear_x=vx_body,
            linear_y=vy_body,
            angular_z=angular_z,
            yaw_source="STM32_YAW",
        )
