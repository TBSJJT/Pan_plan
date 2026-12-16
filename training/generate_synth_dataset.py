#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Physics-consistent synthetic multi-terrain slip dataset generator (50 Hz).

Generates realistic indoor 4WD rubber-tire runs spanning 0% ~ 75% longitudinal slip and
-18 deg ~ +18 deg sideslip across 6 scenarios:
  1. Dry floor baseline (low slip 2%~8%)
  2. Soap-water wet floor circular & figure-8 turns (20%~45% slip)
  3. Thin loose sand tray + towed sled load (35%~72% high slip)
  4. Split-mu surface (left dry / right wet -> strong asymmetric slip + yaw residual)
  5. Aggressive acceleration & braking bursts (positive & negative slip)
  6. Outdoor larger-chassis scale-transfer test set (2b=0.65m, R=0.14m -> zero-shot validation!)

Allows verifying the entire Phase 3 training -> ONNX export -> Phase 4 deployment pipeline
BEFORE real camera data is collected; once real CSVs are extracted from ros2 bags, simply
point train_and_export.py at the real CSV directory!

【中文说明】合成数据生成器，只用于在没有实车数据时跑通“训练->导出->部署”全链路。
它内置了一个简化的滑移模型，在合成数据上得到的指标不代表实车效果。
"""

import argparse
import csv
import math
from pathlib import Path
from typing import Dict, List

import numpy as np

from extract_bag_to_csv import compute_ground_truth_slip


def simulate_episode(
    scenario: str,
    seed: int,
    duration_s: float = 35.0,
    rate_hz: float = 50.0,
    track_width_m: float = 0.266,
    wheel_radius_m: float = 0.050,
) -> Dict[str, np.ndarray]:
    rng = np.random.default_rng(seed)
    dt = 1.0 / rate_hz
    t = np.arange(0.0, duration_s, dt)
    N = len(t)
    b = 0.5 * track_width_m

    # Scale speed linearly with sqrt(track_width) (Froude dynamic similarity)
    v_scale = math.sqrt(track_width_m / 0.266)

    # Generate varied commanded wheel velocities (straights, circles, fig-8, accel bursts)
    vx_cmd = v_scale * (
        0.32
        + 0.14 * np.sin(0.35 * t + rng.uniform(0, 6.28))
        + 0.09 * np.sin(1.1 * t + rng.uniform(0, 6.28))
    )
    wz_cmd = (1.0 / v_scale) * (
        0.55 * np.sin(0.28 * t + rng.uniform(0, 6.28))
        + 0.35 * np.cos(0.75 * t + rng.uniform(0, 6.28))
    )
    if scenario == "accel_bursts":
        vx_cmd = v_scale * (0.28 + 0.24 * np.sign(np.sin(0.9 * t)) * np.abs(np.sin(0.9 * t)) ** 0.4)
        wz_cmd = 0.25 * np.sin(0.4 * t)

    # First-order motor+PI velocity response
    tau_m = 0.06
    v_l_nom = np.zeros(N)
    v_r_nom = np.zeros(N)
    for k in range(1, N):
        vl_t = vx_cmd[k] - b * wz_cmd[k]
        vr_t = vx_cmd[k] + b * wz_cmd[k]
        v_l_nom[k] = v_l_nom[k - 1] + (dt / tau_m) * (vl_t - v_l_nom[k - 1])
        v_r_nom[k] = v_r_nom[k - 1] + (dt / tau_m) * (vr_t - v_r_nom[k - 1])

    # Terrain-dependent physical slip generation (coupled to acceleration, yaw rate, and surface mu)
    dv_l = np.gradient(v_l_nom, dt)
    dv_r = np.gradient(v_r_nom, dt)
    dv_mean = 0.5 * (dv_l + dv_r)

    if scenario == "dry_baseline":
        mu_l, mu_r = 0.85, 0.85
        base_s = 0.04
    elif scenario == "soap_water":
        mu_l, mu_r = 0.42, 0.42
        base_s = 0.22
    elif scenario == "sand_sled":
        mu_l, mu_r = 0.30, 0.30
        base_s = 0.42
    elif scenario == "split_mu":
        mu_l, mu_r = 0.80, 0.32
        base_s = 0.14
    elif scenario == "outdoor_large":
        mu_l, mu_r = 0.38, 0.40
        base_s = 0.28
    else:  # accel_bursts
        mu_l, mu_r = 0.45, 0.45
        base_s = 0.18

    # Physical slip dynamics (smoothly filtered by tire relaxation length)
    patch = 1.0 + 0.30 * np.sin(0.3 * t + rng.uniform(0, 6.28))
    sr_raw = base_s * (0.45 / mu_r) * patch + 0.14 * (dv_r / 9.81) / mu_r + 0.08 * np.tanh(wz_cmd)
    sl_raw = base_s * (0.45 / mu_l) * patch + 0.14 * (dv_l / 9.81) / mu_l - 0.08 * np.tanh(wz_cmd)
    beta_raw = (0.10 / (0.5 * (mu_l + mu_r))) * np.tanh(0.8 * wz_cmd) * (np.abs(vx_cmd) / (0.35 * v_scale))

    sr_dyn = np.zeros(N)
    sl_dyn = np.zeros(N)
    beta_dyn = np.zeros(N)
    tau_slip = 0.12
    for k in range(1, N):
        sr_dyn[k] = sr_dyn[k - 1] + (dt / tau_slip) * (sr_raw[k] - sr_dyn[k - 1])
        sl_dyn[k] = sl_dyn[k - 1] + (dt / tau_slip) * (sl_raw[k] - sl_dyn[k - 1])
        beta_dyn[k] = beta_dyn[k - 1] + (dt / tau_slip) * (beta_raw[k] - beta_dyn[k - 1])

    sr_dyn = np.clip(sr_dyn, -0.45, 0.78)
    sl_dyn = np.clip(sl_dyn, -0.45, 0.78)
    beta_dyn = np.clip(beta_dyn, -0.32, 0.32)

    # Individual 4-wheel encoder speeds (front/rear slight load-transfer split + encoder noise)
    load_split = 0.04 * np.tanh(dv_mean / 1.5) + 0.03 * np.abs(sr_dyn)
    v_lf = v_l_nom * (1.0 + load_split) + rng.normal(0, 0.004 * v_scale, N)
    v_lb = v_l_nom * (1.0 - load_split) + rng.normal(0, 0.004 * v_scale, N)
    v_rf = v_r_nom * (1.0 + load_split) + rng.normal(0, 0.004 * v_scale, N)
    v_rb = v_r_nom * (1.0 - load_split) + rng.normal(0, 0.004 * v_scale, N)

    # Ground-truth body kinematics resulting from true slip
    v_r_gt = v_r_nom * np.where(sr_dyn >= 0, 1 - sr_dyn, 1 / (1 + sr_dyn))
    v_l_gt = v_l_nom * np.where(sl_dyn >= 0, 1 - sl_dyn, 1 / (1 + sl_dyn))
    vx_gt = 0.5 * (v_r_gt + v_l_gt)
    vy_gt = vx_gt * np.tan(beta_dyn)
    wz_gt = (v_r_gt - v_l_gt) / (2.0 * b)

    # Realistic onboard ICM20602 measurements (proper body-frame accelerations + gyro + sensor noise)
    dvx_gt = np.gradient(vx_gt, dt)
    dvy_gt = np.gradient(vy_gt, dt)
    ax_imu = dvx_gt - wz_gt * vy_gt + rng.normal(0, 0.08, N)
    ay_imu = dvy_gt + wz_gt * vx_gt + rng.normal(0, 0.08, N)
    wz_imu = wz_gt + rng.normal(0, 0.012, N)

    # Recompute exact ground-truth labels using the identical formula as extract_bag_to_csv.py
    # moving 是车体运动标志，逐通道有效性由 valid 单独保存。
    s_r, s_l, beta_rad, valid = compute_ground_truth_slip(
        0.5 * (v_rf + v_rb), 0.5 * (v_lf + v_lb), vx_gt, vy_gt, wz_gt, half_track_m=b
    )

    return {
        "t_sec": t,
        "v_lf": v_lf, "v_rf": v_rf, "v_lb": v_lb, "v_rb": v_rb,
        "ax_imu": ax_imu, "ay_imu": ay_imu, "wz_imu": wz_imu,
        "vx_gt": vx_gt, "vy_gt": vy_gt, "wz_gt": wz_gt,
        "s_r": s_r, "s_l": s_l, "beta_rad": beta_rad, "moving": (np.hypot(vx_gt, vy_gt) >= 0.05).astype(int),
        "valid_r": valid[:, 0], "valid_l": valid[:, 1], "valid_beta": valid[:, 2],
        "wheel_radius_m": np.full(N, wheel_radius_m), "track_width_m": np.full(N, track_width_m),
        "label_version": np.full(N, 2), "is_synthetic": np.ones(N, dtype=int),
    }


def save_episode_csv(ep: Dict[str, np.ndarray], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cols = list(ep.keys())
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols)
        n = len(ep["t_sec"])
        for k in range(n):
            w.writerow([int(ep[c][k]) if ep[c].dtype.kind in "biu" else repr(float(ep[c][k])) for c in cols])


def generate_all(out_dir: Path) -> None:
    train_scenarios: List[str] = [
        "dry_baseline", "dry_baseline",
        "soap_water", "soap_water", "soap_water",
        "sand_sled", "sand_sled",
        "split_mu", "split_mu",
        "accel_bursts", "accel_bursts",
    ]
    for idx, sc in enumerate(train_scenarios):
        ep = simulate_episode(sc, seed=100 + idx, duration_s=35.0, track_width_m=0.266)
        save_episode_csv(ep, out_dir / "train" / f"indoor_{idx:02d}_{sc}.csv")

    test_scenarios: List[str] = ["soap_water", "sand_sled", "split_mu", "accel_bursts"]
    for idx, sc in enumerate(test_scenarios):
        ep = simulate_episode(sc, seed=500 + idx, duration_s=35.0, track_width_m=0.266)
        save_episode_csv(ep, out_dir / "test_indoor" / f"test_{idx:02d}_{sc}.csv")

    # Zero-shot outdoor large-chassis test (2.44x wider track width: 0.65m vs 0.266m!)
    ep_out = simulate_episode("outdoor_large", seed=900, duration_s=40.0, track_width_m=0.650, wheel_radius_m=0.140)
    save_episode_csv(ep_out, out_dir / "test_outdoor_zeroshot" / "outdoor_00_large.csv")
    print(f"Generated synthetic multi-terrain datasets in {out_dir}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent / "data_synth")
    generate_all(parser.parse_args().out_dir)
