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
  - Computes ground-truth (s_r, s_l, beta_rad) with per-channel validity masks.

【中文说明】离线数据准备：ros2 bag -> 训练 CSV
  1. 从机器人 bag 读 /wheel_states（四轮角速度）和 /imu/data_raw，从 PC bag 读俯拍相机真值 /gt/twist
  2. 用 IMU 陀螺 wz 与相机真值 wz 做互相关，估计两台机器的时钟偏差并补偿
  3. 线性插值到统一的 50 Hz 时间网格
  4. 用真值速度计算滑移率标签并写 CSV
"""

import argparse
import csv
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.signal import correlate

# Allow offline training in a Python venv without a sourced ROS installation.
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "delivery_base"))
from delivery_base.slip import beta_label, wheel_label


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

    原理：同一辆车的横摆角速度被 IMU 和相机同时测到，两条曲线形状相同、只差一个时移；
    将它们插值到 100 Hz 网格、去均值后做互相关，相关峰位置即时钟偏差。
    要求录制中必须有足够的转弯（std(wz) >= 0.05 rad/s），否则无法可靠对时。
    """
    t0 = max(float(t_imu[0]), float(t_gt[0]))
    t1 = min(float(t_imu[-1]), float(t_gt[-1]))
    if t1 - t0 < 2.0:
        raise ValueError("Insufficient time overlap for synchronization")
    t_grid = np.arange(t0, t1, grid_dt)
    a = np.interp(t_grid, t_imu, wz_imu)
    b = np.interp(t_grid, t_gt, wz_gt)
    a = a - np.mean(a)
    b = b - np.mean(b)
    if np.std(a) < 0.05 or np.std(b) < 0.05:
        raise ValueError("Weak yaw excitation in overlap")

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
    """Return signed traction/braking labels and independent [R,L,beta] validity."""
    # 由车体真值速度反推左右侧轮地接触点的“对地速度”：v ± b*wz
    vr = vx_gt + half_track_m * wz_gt
    vl = vx_gt - half_track_m * wz_gt
    # wheel_label: s = (|轮速| - |对地速度|) / max(|轮速|, |对地速度|)
    #   s>0 驱动打滑(轮子转得比车走得快)，s<0 制动滑移，取值 (-1, 1]；
    #   轮速太低或轮速与对地速度反向时无定义 -> 该通道 valid=False，训练时被 mask 掉
    # beta_label: beta = atan(vy/vx)，|vx| 太小或 |beta|>0.55 rad 时无效
    label = np.vectorize(wheel_label, otypes=[float, bool])
    sr, mr = label(v_r_enc, vr, v_min)
    sl, ml = label(v_l_enc, vl, v_min)
    beta, mb = np.vectorize(beta_label, otypes=[float, bool])(vx_gt, vy_gt, v_min)
    return sr, sl, beta, np.stack([mr, ml, mb], axis=-1)


def extract_and_save(
    robot_bag: str,
    gt_bag: Optional[str],
    out_csv: str,
    wheel_radius_m: float = 0.050,
    track_width_m: float = 0.266,
    rate_hz: float = 50.0,
    auto_xcorr: bool = True,
) -> None:
    if min(wheel_radius_m, track_width_m, rate_hz) <= 0:
        raise ValueError("Invalid geometry or sampling rate")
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
    # /wheel_states.velocity 是轮子角速度 [rad/s]，顺序为 [LF, RF, LB, RB]，乘半径得线速度 [m/s]
    w_vel = np.array([list(m.velocity[:4]) for _, m in wheel_msgs], dtype=float) * wheel_radius_m

    t_i = np.array([t for t, _ in imu_msgs], dtype=float)
    ax_i = np.array([m.linear_acceleration.x for _, m in imu_msgs], dtype=float)
    ay_i = np.array([m.linear_acceleration.y for _, m in imu_msgs], dtype=float)
    wz_i = np.array([m.angular_velocity.z for _, m in imu_msgs], dtype=float)

    t_g = np.array([t for t, _ in gt_msgs], dtype=float)
    vx_g = np.array([m.twist.linear.x for _, m in gt_msgs], dtype=float)
    vy_g = np.array([m.twist.linear.y for _, m in gt_msgs], dtype=float)
    wz_g = np.array([m.twist.angular.z for _, m in gt_msgs], dtype=float)

    for times in (t_w, t_i, t_g):
        # 时间戳必须严格递增且无 >150 ms 的断档，否则插值会“捷造”缺失的数据
        if not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0):
            raise ValueError("Non-monotonic input timestamps. Split or repair this recording.")
        if np.any(np.diff(times) > 0.15):
            raise ValueError("Gap >150 ms. Split recording before resampling.")
    lag_sec = 0.0
    if auto_xcorr and (np.std(wz_i) < 0.05 or np.std(wz_g) < 0.05):
        raise ValueError("Weak yaw excitation. Verify clocks then use --no-xcorr or include turns.")
    if auto_xcorr:
        lag_sec = estimate_time_offset_xcorr(t_i, wz_i, t_g, wz_g)
        t_g = t_g - lag_sec  # 把相机真值的时间轴平移到机器人时钟下
        print(f"[TimeSync] Cross-correlation lag applied to /gt/twist: {lag_sec*1000:+.1f} ms")

    t_start = max(float(t_w[0]), float(t_i[0]), float(t_g[0]))
    t_end = min(float(t_w[-1]), float(t_i[-1]), float(t_g[-1]))
    if t_end <= t_start + 0.5:
        raise RuntimeError("No overlapping time window between robot bag and GT bag!")

    dt = 1.0 / rate_hz
    # 取三路数据的时间交集，建立统一 50 Hz 网格，各信号线性插值到该网格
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
    s_r, s_l, beta, valid = compute_ground_truth_slip(
        v_r_enc, v_l_enc, vx_gt, vy_gt, wz_gt, half_track_m=0.5 * track_width_m
    )

    out_path = Path(out_csv)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "t_sec", "v_lf", "v_rf", "v_lb", "v_rb",
        "ax_imu", "ay_imu", "wz_imu",
        "vx_gt", "vy_gt", "wz_gt",
        "s_r", "s_l", "beta_rad", "moving", "valid_r", "valid_l", "valid_beta",
        "wheel_radius_m", "track_width_m", "label_version",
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
                int(np.hypot(vx_gt[k], vy_gt[k]) >= 0.05), *valid[k].astype(int),
                wheel_radius_m, track_width_m, 2,
            ])
    print(f"Exported {len(t_grid)} synchronized {rate_hz:g}Hz samples to {out_path}")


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
