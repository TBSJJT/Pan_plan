#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS-independent ONNX Runtime (CPU FP32) streaming slip estimator engine.
Supports both:
  - 'gru'  : Scale-independent 10-dim wheel + IMU physical residual 1-layer GRU
  - 'narx' : Korayem et al. (2024) 4-dim wheel input NARX (d_u=3, d_y=3) in Parallel mode
"""

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time
from typing import Deque, Optional, Tuple

import numpy as np
import onnxruntime as ort

from delivery_base.slip import MIN_SPEED
from slip_estimator.provenance import validate_export

GRAVITY = 9.80665


@dataclass(frozen=True)
class SlipInferenceResult:
    s_r: float
    s_l: float
    beta_rad: float
    latency_ms: float


class OnnxSlipEngine:
    """Stateful O(1) single-frame ONNX Runtime CPU FP32 slip estimator."""

    def __init__(
        self,
        model_type: str,
        model_path: str,
        scaler_path: str,
        track_width_m: float = 0.266,
        skid_steer_chi: float = 1.0,
        dt: float = 0.02,
        min_moving_speed_mps: float = 0.04,
        output_ema_alpha: float = 0.75,
        require_real: bool = False,
        wheel_radius_m: float = 0.05,
    ) -> None:
        self.model_type = model_type.lower()
        if self.model_type not in ("gru", "narx"):
            raise ValueError(f"Unsupported model_type: {model_type}")

        self.track_width_m = max(0.05, float(track_width_m))
        self.eff_track_m = max(0.05, self.track_width_m * float(skid_steer_chi))
        self.dt = max(1e-3, float(dt))
        self.min_moving_speed_mps = float(min_moving_speed_mps)
        self.output_ema_alpha = max(0.05, min(1.0, float(output_ema_alpha)))

        # Characteristic Froude scales (exact match with training/features.py)
        self.v0 = math.sqrt(GRAVITY * self.track_width_m)
        self.w0 = math.sqrt(GRAVITY / self.track_width_m)
        self.dw0 = GRAVITY / self.track_width_m
        self.v_eps = 0.05 * self.v0

        scaler = json.loads(Path(scaler_path).read_text(encoding="utf-8"))
        if require_real:
            validate_export(self.model_type, model_path, scaler, track_width_m,
                            wheel_radius_m, skid_steer_chi, dt)
        self.narx_d_u = int(scaler.get("narx_d_u", 3))
        self.narx_d_y = int(scaler.get("narx_d_y", 3))
        self.narx_mean = np.asarray(scaler["narx_mean"], dtype=np.float32)
        self.narx_std = np.asarray(scaler["narx_std"], dtype=np.float32)

        self.gru_hidden_dim = int(scaler.get("gru_hidden_dim", 32))
        self.gru_mean = np.asarray(scaler["gru_mean"], dtype=np.float32)
        self.gru_std = np.asarray(scaler["gru_std"], dtype=np.float32)

        for m, sd, dim in ((self.narx_mean, self.narx_std, 4), (self.gru_mean, self.gru_std, 10)):
            if m.shape != (dim,) or sd.shape != (dim,) or not np.isfinite(m).all() or not np.all(np.isfinite(sd) & (sd > 0)):
                raise ValueError("Invalid scaler")
        # Single-thread CPU execution avoids thread-pool wakeup overhead on tiny (<20 KB) models
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(model_path), sess_options=opts, providers=["CPUExecutionProvider"]
        )

        self._prev_vr: Optional[float] = None
        self._prev_vl: Optional[float] = None
        self._prev_vw: Optional[float] = None
        self._prev_wz: Optional[float] = None
        self._ema_out: Optional[np.ndarray] = None
        self._stationary_steps = 0

        self._h_state = np.zeros((1, 1, self.gru_hidden_dim), dtype=np.float32)
        self._u_hist: Deque[np.ndarray] = deque(maxlen=self.narx_d_u)
        self._y_hist: Deque[np.ndarray] = deque(maxlen=self.narx_d_y)
        self.reset()

    def reset(self) -> None:
        self._prev_vr = None
        self._prev_vl = None
        self._prev_vw = None
        self._prev_wz = None
        self._ema_out = None
        self._stationary_steps = 0
        self._h_state = np.zeros((1, 1, self.gru_hidden_dim), dtype=np.float32)
        self._u_hist.clear()
        self._y_hist.clear()
        for _ in range(self.narx_d_u):
            self._u_hist.append(np.zeros(4, dtype=np.float32))
        for _ in range(self.narx_d_y):
            self._y_hist.append(np.zeros(3, dtype=np.float32))

    def step(
        self,
        v_lf: float,
        v_rf: float,
        v_lb: float,
        v_rb: float,
        ax_imu: float,
        ay_imu: float,
        wz_imu: float,
        dt_override: Optional[float] = None,
    ) -> SlipInferenceResult:
        dt = self.dt if dt_override is None else max(0.005, min(0.10, float(dt_override)))
        v_l = 0.5 * (v_lf + v_lb)
        v_r = 0.5 * (v_rf + v_rb)
        v_w = 0.5 * (v_r + v_l)
        w_w = (v_r - v_l) / self.eff_track_m

        if self._prev_vw is None:
            dv_r = dv_l = dv_w = dwz = 0.0
        else:
            dv_r = max(-15.0, min(15.0, (v_r - self._prev_vr) / dt))
            dv_l = max(-15.0, min(15.0, (v_l - self._prev_vl) / dt))
            dv_w = max(-15.0, min(15.0, (v_w - self._prev_vw) / dt))
            dwz = max(-40.0, min(40.0, (wz_imu - self._prev_wz) / dt))

        self._prev_vr, self._prev_vl, self._prev_vw, self._prev_wz = v_r, v_l, v_w, wz_imu

        t0 = time.perf_counter()
        if self.model_type == "gru":
            x_raw = np.array(
                [
                    v_r / self.v0,
                    v_l / self.v0,
                    (v_r - v_l) / max(abs(v_r) + abs(v_l), self.v_eps),
                    (v_lf - v_lb) / max(abs(v_l), self.v_eps),
                    (v_rf - v_rb) / max(abs(v_r), self.v_eps),
                    (dv_w - ax_imu) / GRAVITY,
                    (w_w - wz_imu) / self.w0,
                    ay_imu / GRAVITY,
                    wz_imu / self.w0,
                    dwz / self.dw0,
                ],
                dtype=np.float32,
            )
            x_n = ((x_raw - self.gru_mean) / self.gru_std).reshape(1, 1, 10)
            y_out, h_next = self.session.run(None, {"x_step": x_n, "h_prev": self._h_state})
            self._h_state = h_next
            raw_pred = y_out[0].astype(np.float32)
        else:
            u_raw = np.array(
                [v_r / self.v0, v_l / self.v0, dv_r / GRAVITY, dv_l / GRAVITY],
                dtype=np.float32,
            )
            u_n = (u_raw - self.narx_mean) / self.narx_std
            self._u_hist.appendleft(u_n)
            feat = np.concatenate(list(self._u_hist) + list(self._y_hist), axis=0).reshape(1, -1)
            raw_pred = self.session.run(None, {"narx_feat": feat})[0][0].astype(np.float32)
            self._y_hist.appendleft(np.clip(raw_pred, -0.99, 1.0))
        latency_ms = (time.perf_counter() - t0) * 1000.0

        if not np.isfinite(raw_pred).all():
            self.reset()
            raise ValueError("Non-finite model output")
        # Physical safety clamp
        pred = np.array(
            [
                max(-0.99, min(1.0, float(raw_pred[0]))),
                max(-0.99, min(1.0, float(raw_pred[1]))),
                max(-0.55, min(0.55, float(raw_pred[2]))),
            ],
            dtype=np.float32,
        )

        # Zero-speed guard: smoothly reset when wheels are stationary
        if max(abs(v_l), abs(v_r)) < self.min_moving_speed_mps:
            pred[:] = 0.0
            self._stationary_steps += 1
            if self._stationary_steps >= 25:
                self._h_state *= 0.9
        else:
            self._stationary_steps = 0

        if self._ema_out is None:
            self._ema_out = pred
        else:
            a = self.output_ema_alpha
            self._ema_out = a * pred + (1.0 - a) * self._ema_out

        # Never reuse EMA through a zero crossing or a stopped wheel.
        for i, speed in enumerate((v_r, v_l, v_w)):
            if abs(speed) < max(MIN_SPEED, self.min_moving_speed_mps):
                self._ema_out[i] = 0.0

        return SlipInferenceResult(
            s_r=float(self._ema_out[0]),
            s_l=float(self._ema_out[1]),
            beta_rad=float(self._ema_out[2]),
            latency_ms=latency_ms,
        )
