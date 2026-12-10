#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline ros2 bag parser, cross-correlation time-sync, and ground-truth slip label calculator.

Supports BOTH recording setups:
  1. Single bag (PC & RK3588 on same ROS_DOMAIN_ID):
       python3 extract_bag_to_csv.py --robot-bag bags/run_01 --out data/run_01.csv
  2. Dual bags (RK3588 records onboard topics, PC records /gt/twist):
       python3 extract_bag_to_csv.py --robot-bag bags/rk3588_01 --gt-bag bags/pc_gt_01 --out data/run_01.csv

Key features:
  - Automatic millisecond-precision clock-offset estimation via cross-correlation between
    onboard IMU wz (/imu/data_raw) and overhead camera ground-truth wz (/gt/twist).
  - Uniform resampling onto 50 Hz grid (dt = 0.02 s).
  - Computes ground-truth (s_r, s_l, beta_rad) per Korayem (2024) Eq. 15 with low-speed mask.
"""

import argparse
import csv
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.signal import correlate


def read_ros2_bag_topics(bag_path: str, target_topics: List[str]) -> Dict[str, List[Tuple[float, object]]]:
    """Read selected topics from a ROS2 bag (sqlite3 or mcap) using rosbag2_py."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag_dir = Path(bag_path)
    storage_id = "mcap" if any(bag_dir.glob("*.mcap")) else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    type_map = {name: get_message(topic_types[name]) for name in target_topics if name in topic_types}
    result: Dict[str, List[Tuple[float, object]]] = {name: [] for name in target_topics}

    while reader.has_next():
        topic, raw_data, bag_t_ns = reader.read_next()
        if topic not in type_map:
            continue
        msg = deserialize_message(raw_data, type_map[topic])
        if hasattr(msg, "header"):
            t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        else:
            t_sec = bag_t_ns * 1e-9
        result[topic].append((t_sec, msg))
    return result


def estimate_time_offset_xcorr(
    t_imu: np.ndarray,
    wz_imu: np.ndarray,
    t_gt: np.ndarray,
    wz_gt: np.ndarray,
    max_lag_sec: float = 2.0,
    grid_dt: float = 0.01,
) -> float:
    """
    Find dt_offset such that wz_gt(t + dt_offset) best aligns with wz_imu(t).
    Works even if PC and RK3588 clocks drift by up to +/- max_lag_sec.
    """
    t0 = max(float(t_imu[0]), float(t_gt[0]))
    t1 = min(float(t_imu[-1]), float(t_gt[-1]))
    if t1 - t0 < 2.0:
        return 0.0
    t_grid = np.arange(t0, t1, grid_dt)
    a = np.interp(t_grid, t_imu, wz_imu)
    b = np.interp(t_grid, t_gt, wz_gt)
    a = a - np.mean(a)
    b = b - np.mean(b)
    if np.std(a) < 0.05 or np.std(b) < 0.05:
        return 0.0

    n = len(a)
    corr = correlate(b, a, mode="full")
    lag_idx = np.arange(-(n - 1), n)
    # Normalize by overlap length to eliminate edge-shrinkage bias toward zero lag
    overlap = n - np.abs(lag_idx)
    corr_norm = corr / np.maximum(overlap, 1)
    lags = lag_idx * grid_dt
    mask = np.abs(lags) <= max_lag_sec
    best_lag = float(lags[mask][np.argmax(corr_norm[mask])])
    return best_lag


def compute_ground_truth_slip(
    v_r_enc: np.ndarray,
    v_l_enc: np.ndarray,
    vx_gt: np.ndarray,
    vy_gt: np.ndarray,
    wz_gt: np.ndarray,
    half_track_m: float,
    v_min: float = 0.05,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Compute Korayem (2024) ground-truth slip parameters:
      s_r = (v_R_enc - v_R_gt) / max(|v_R_enc|, |v_R_gt|, v_min)
      s_l = (v_L_enc - v_L_gt) / max(|v_L_enc|, |v_L_gt|, v_min)
      beta = atan2(vy_gt, max(|vx_gt|, v_min)) * sign(vx_gt)
    Returns (s_r, s_l, beta_rad, moving_mask).
    """
    v_r_gt = vx_gt + half_track_m * wz_gt
    v_l_gt = vx_gt - half_track_m * wz_gt

    denom_r = np.maximum(np.maximum(np.abs(v_r_enc), np.abs(v_r_gt)), v_min)
    denom_l = np.maximum(np.maximum(np.abs(v_l_enc), np.abs(v_l_gt)), v_min)

    s_r = np.clip((v_r_enc - v_r_gt) / denom_r, -0.90, 0.90)
    s_l = np.clip((v_l_enc - v_l_gt) / denom_l, -0.90, 0.90)

    # Zero slip when practically stationary to avoid dividing noise by noise
    moving_r = np.maximum(np.abs(v_r_enc), np.abs(v_r_gt)) >= v_min
    moving_l = np.maximum(np.abs(v_l_enc), np.abs(v_l_gt)) >= v_min
    s_r = np.where(moving_r, s_r, 0.0)
    s_l = np.where(moving_l, s_l, 0.0)

    speed_gt = np.hypot(vx_gt, vy_gt)
    moving = speed_gt >= v_min
    beta_rad = np.where(
        moving,
        np.clip(np.arctan2(vy_gt, np.maximum(np.abs(vx_gt), v_min)), -0.60, 0.60),
        0.0,
    )
    return s_r, s_l, beta_rad, moving


def extract_and_save(
    robot_bag: str,
    gt_bag: Optional[str],
    out_csv: str,
    wheel_radius_m: float = 0.050,
    track_width_m: float = 0.266,
    rate_hz: float = 50.0,
    auto_xcorr: bool = True,
) -> None:
    robot_topics = ["/wheel_states", "/imu/data_raw", "/imu/data"]
    gt_topics = ["/gt/twist"]

    if gt_bag is None:
        data = read_ros2_bag_topics(robot_bag, robot_topics + gt_topics)
        gt_data = data
    else:
        data = read_ros2_bag_topics(robot_bag, robot_topics)
        gt_data = read_ros2_bag_topics(gt_bag, gt_topics)

    wheel_msgs = data["/wheel_states"]
    imu_msgs = data["/imu/data_raw"] if data["/imu/data_raw"] else data["/imu/data"]
    gt_msgs = gt_data["/gt/twist"]

    if not wheel_msgs or not imu_msgs or not gt_msgs:
        raise RuntimeError(
            f"Missing required topics: wheels={len(wheel_msgs)}, imu={len(imu_msgs)}, gt_twist={len(gt_msgs)}"
        )

    t_w = np.array([t for t, _ in wheel_msgs], dtype=float)
    w_vel = np.array([list(m.velocity[:4]) for _, m in wheel_msgs], dtype=float) * wheel_radius_m

    t_i = np.array([t for t, _ in imu_msgs], dtype=float)
    ax_i = np.array([m.linear_acceleration.x for _, m in imu_msgs], dtype=float)
    ay_i = np.array([m.linear_acceleration.y for _, m in imu_msgs], dtype=float)
    wz_i = np.array([m.angular_velocity.z for _, m in imu_msgs], dtype=float)

    t_g = np.array([t for t, _ in gt_msgs], dtype=float)
    vx_g = np.array([m.twist.linear.x for _, m in gt_msgs], dtype=float)
    vy_g = np.array([m.twist.linear.y for _, m in gt_msgs], dtype=float)
    wz_g = np.array([m.twist.angular.z for _, m in gt_msgs], dtype=float)

    lag_sec = 0.0
    if auto_xcorr:
        lag_sec = estimate_time_offset_xcorr(t_i, wz_i, t_g, wz_g)
        t_g = t_g - lag_sec
        print(f"[TimeSync] Cross-correlation lag applied to /gt/twist: {lag_sec*1000:+.1f} ms")

    t_start = max(float(t_w[0]), float(t_i[0]), float(t_g[0]))
    t_end = min(float(t_w[-1]), float(t_i[-1]), float(t_g[-1]))
    if t_end <= t_start + 0.5:
        raise RuntimeError("No overlapping time window between robot bag and GT bag!")

    dt = 1.0 / rate_hz
    t_grid = np.arange(t_start, t_end, dt)

    v_lf = np.interp(t_grid, t_w, w_vel[:, 0])
    v_rf = np.interp(t_grid, t_w, w_vel[:, 1])
    v_lb = np.interp(t_grid, t_w, w_vel[:, 2])
    v_rb = np.interp(t_grid, t_w, w_vel[:, 3])

    ax = np.interp(t_grid, t_i, ax_i)
    ay = np.interp(t_grid, t_i, ay_i)
    wz = np.interp(t_grid, t_i, wz_i)

    vx_gt = np.interp(t_grid, t_g, vx_g)
    vy_gt = np.interp(t_grid, t_g, vy_g)
    wz_gt = np.interp(t_grid, t_g, wz_g)

    v_l_enc = 0.5 * (v_lf + v_lb)
    v_r_enc = 0.5 * (v_rf + v_rb)
    s_r, s_l, beta, moving = compute_ground_truth_slip(
        v_r_enc, v_l_enc, vx_gt, vy_gt, wz_gt, half_track_m=0.5 * track_width_m
    )

    out_path = Path(out_csv)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "t_sec", "v_lf", "v_rf", "v_lb", "v_rb",
        "ax_imu", "ay_imu", "wz_imu",
        "vx_gt", "vy_gt", "wz_gt",
        "s_r", "s_l", "beta_rad", "moving",
    ]
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for k in range(len(t_grid)):
            writer.writerow([
                f"{t_grid[k] - t_start:.4f}",
                f"{v_lf[k]:.5f}", f"{v_rf[k]:.5f}", f"{v_lb[k]:.5f}", f"{v_rb[k]:.5f}",
                f"{ax[k]:.5f}", f"{ay[k]:.5f}", f"{wz[k]:.5f}",
                f"{vx_gt[k]:.5f}", f"{vy_gt[k]:.5f}", f"{wz_gt[k]:.5f}",
                f"{s_r[k]:.5f}", f"{s_l[k]:.5f}", f"{beta[k]:.5f}",
                int(moving[k]),
            ])
    print(f"Exported {len(t_grid)} synchronized 50Hz samples to {out_path}")


def main() -> None:
    p = argparse.ArgumentParser(description="Extract synchronized slip training CSV from ROS2 bags.")
    p.add_argument("--robot-bag", required=True, help="Path to robot ROS2 bag directory")
    p.add_argument("--gt-bag", default=None, help="Optional separate PC ground-truth bag directory")
    p.add_argument("--out", required=True, help="Output CSV path")
    p.add_argument("--wheel-radius", type=float, default=0.050, help="Effective wheel radius [m]")
    p.add_argument("--track-width", type=float, default=0.266, help="Track width 2b [m]")
    p.add_argument("--rate", type=float, default=50.0, help="Resampling frequency [Hz]")
    p.add_argument("--no-xcorr", action="store_true", help="Disable cross-correlation time alignment")
    args = p.parse_args()

    extract_and_save(
        robot_bag=args.robot_bag,
        gt_bag=args.gt_bag,
        out_csv=args.out,
        wheel_radius_m=args.wheel_radius,
        track_width_m=args.track_width,
        rate_hz=args.rate,
        auto_xcorr=not args.no_xcorr,
    )


if __name__ == "__main__":
    main()
