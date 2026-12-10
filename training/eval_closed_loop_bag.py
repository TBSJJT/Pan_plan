#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 4 & 5 Closed-Loop Experiment Evaluator (Indoor /gt/pose or Outdoor RTK /rtk/odom).

Compares two recorded ros2 bags ('No Compensation' vs 'Slip-Compensated ASMC'):
  python3 eval_closed_loop_bag.py --nocomp-bag bags/circle_nocomp --comp-bag bags/circle_comp       --gt-topic /gt/pose --out eval_circle.png
"""

import argparse
from pathlib import Path
from typing import Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from extract_bag_to_csv import read_ros2_bag_topics


def load_xy_from_bag(bag_path: str, gt_topic: str, ref_topic: str = "/asmc/reference_pose") -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    data = read_ros2_bag_topics(bag_path, [gt_topic, ref_topic])
    gt_msgs = data[gt_topic]
    ref_msgs = data[ref_topic]
    if not gt_msgs or not ref_msgs:
        raise RuntimeError(f"Bag {bag_path} missing {gt_topic} ({len(gt_msgs)}) or {ref_topic} ({len(ref_msgs)})")

    def _xy(msg):
        if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
            return float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
        return float(msg.pose.position.x), float(msg.pose.position.y)

    tg = np.array([t for t, _ in gt_msgs])
    xg, yg = np.array([_xy(m)[0] for _, m in gt_msgs]), np.array([_xy(m)[1] for _, m in gt_msgs])
    tr = np.array([t for t, _ in ref_msgs])
    xr, yr = np.array([_xy(m)[0] for _, m in ref_msgs]), np.array([_xy(m)[1] for _, m in ref_msgs])

    t0, t1 = max(tg[0], tr[0]), min(tg[-1], tr[-1])
    t = np.arange(t0, t1, 0.02)
    return t - t0, np.interp(t, tg, xg), np.interp(t, tg, yg), np.interp(t, tr, xr), np.interp(t, tr, yr)


def main() -> None:
    p = argparse.ArgumentParser(description="Evaluate A/B closed-loop tracking bags.")
    p.add_argument("--nocomp-bag", required=True)
    p.add_argument("--comp-bag", required=True)
    p.add_argument("--gt-topic", default="/gt/pose", help="/gt/pose (indoor) or /rtk/odom (outdoor)")
    p.add_argument("--out", default="closed_loop_ab_result.png")
    args = p.parse_args()

    t_no, x_no, y_no, xr_no, yr_no = load_xy_from_bag(args.nocomp_bag, args.gt_topic)
    t_cp, x_cp, y_cp, xr_cp, yr_cp = load_xy_from_bag(args.comp_bag, args.gt_topic)

    ep_no = np.hypot(x_no - xr_no, y_no - yr_no)
    ep_cp = np.hypot(x_cp - xr_cp, y_cp - yr_cp)
    rmse_no, rmse_cp = float(np.sqrt(np.mean(ep_no**2))), float(np.sqrt(np.mean(ep_cp**2)))
    drop = (1.0 - rmse_cp / max(1e-9, rmse_no)) * 100.0

    print(f"No-Comp RMSE : {rmse_no:.4f} m (Max={np.max(ep_no):.4f} m, IAE={np.trapezoid(ep_no, t_no):.3f} m*s)")
    print(f"ASMC+Comp RMSE: {rmse_cp:.4f} m (Max={np.max(ep_cp):.4f} m, IAE={np.trapezoid(ep_cp, t_cp):.3f} m*s)")
    print(f"Error Reduction: {drop:.1f}%")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8), dpi=220)
    ax1.plot(xr_cp, yr_cp, "k-", lw=2.0, label="Reference")
    ax1.plot(x_no, y_no, "--", lw=1.6, label=f"No Comp (RMSE={rmse_no:.3f}m)")
    ax1.plot(x_cp, y_cp, "-", lw=1.8, label=f"ASMC + Slip Comp (RMSE={rmse_cp:.3f}m)")
    ax1.set_aspect("equal")
    ax1.grid(True, alpha=0.4)
    ax1.legend()
    ax1.set_title("Ground-Truth Trajectory Comparison")

    ax2.plot(t_no, ep_no, "--", lw=1.6, label="No Comp")
    ax2.plot(t_cp, ep_cp, "-", lw=1.8, label="ASMC + Slip Comp")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Euclidean Error e_p (m)")
    ax2.grid(True, alpha=0.4)
    ax2.legend()
    ax2.set_title(f"Tracking Error (RMSE Drop: {drop:.1f}%)")

    fig.tight_layout()
    fig.savefig(Path(args.out), dpi=220)
    plt.close(fig)
    print(f"Saved A/B figure to {args.out}")


if __name__ == "__main__":
    main()
