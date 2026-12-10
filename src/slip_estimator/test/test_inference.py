#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for ONNX Runtime FP32 streaming slip estimator."""

from pathlib import Path
from slip_estimator.inference import OnnxSlipEngine


def test_gru_and_narx_onnx_engines():
    models_dir = Path(__file__).resolve().parent.parent / "models"
    scaler = models_dir / "scaler.json"

    for mtype, fname in [("gru", "gru_imu_slip.onnx"), ("narx", "narx_baseline.onnx")]:
        eng = OnnxSlipEngine(mtype, str(models_dir / fname), str(scaler))
        # Standstill check -> outputs 0
        r0 = eng.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        assert r0.s_r == 0.0 and r0.s_l == 0.0 and r0.beta_rad == 0.0
        # Moving with slip (wheel accel > IMU accel)
        for _ in range(15):
            r = eng.step(0.40, 0.42, 0.39, 0.41, 0.1, 0.2, 0.15)
        assert -0.85 <= r.s_r <= 0.85
        assert -0.85 <= r.s_l <= 0.85
        assert -0.55 <= r.beta_rad <= 0.55
        assert r.latency_ms < 5.0
