#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 4 & 5 Closed-Loop Experiment Evaluator (Indoor /gt/pose or Outdoor RTK /rtk/odom).

Compares two recorded ros2 bags ('No Compensation' vs 'Slip-Compensated ASMC'):
  python3 eval_closed_loop_bag.py --nocomp-bag bags/circle_nocomp --comp-bag bags/circle_comp       --gt-topic /gt/pose --out eval_circle.png
"""

import argparse
from pathlib import Path
import json
import math
from scipy.integrate import trapezoid

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from extract_bag_to_csv import read_ros2_bag_topics


REF = "/asmc/reference_pose"
LAT = "/slip_est/latency_ms"


def poses(messages, offset=0.0):
    rows = []
    for stamp, msg in messages:
        pose = getattr(msg.pose, "pose", msg.pose)
        q = pose.orientation
        if not 0.95 < q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1.05:
            raise ValueError("Invalid pose quaternion")
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        rows.append([stamp - offset, pose.position.x, pose.position.y, yaw])
    a = np.asarray(rows, dtype=float)
    if len(a) < 2 or not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0):
        raise ValueError("Need finite, strictly increasing pose samples")
    a[:, 3] = np.unwrap(a[:, 3])
    return a


def sample(a, t, max_gap=0.15):
    right = np.clip(np.searchsorted(a[:, 0], t), 1, len(a) - 1)
    valid = (t >= a[0, 0]) & (t <= a[-1, 0]) & (a[right, 0] - a[right-1, 0] <= max_gap)
    values = np.column_stack([np.interp(t, a[:, 0], v) for v in a[:, 1:].T])
    return values, valid


def align(values, origin):
    """One initial rigid transform only. Never fit a complete trajectory."""
    angle = origin[2] - values[0, 2]
    c, s = np.cos(angle), np.sin(angle)
    return (values[:, :2] - values[0, :2]) @ np.array([[c, s], [-s, c]]) + origin[:2]


def evaluate(data, gt_topic, offset=0.0):
    ref, gt = poses(data[REF]), poses(data[gt_topic], offset)
    start, end = ref[0, 0], ref[-1, 0]
    if end - start < 0.2:
        raise ValueError("Reference trajectory too short")
    t = np.linspace(start, end, round((end-start)*50)+1)
    refv, ok = sample(ref, t)
    gtv, good = sample(gt, t)
    ok &= good
    if not ok[0] or not ok[-1] or np.mean(ok) < 0.95:
        raise ValueError(f"Missing endpoints or insufficient GT/reference coverage: {ok.mean():.1%}")
    # The reference origin is fixed at arm time. Use odometry if available to
    # preserve an initial tracking error instead of fitting it away.
    origin = refv[0]
    if data.get("/odom"):
        ov, valid = sample(poses(data["/odom"]), t)
        if valid[0]:
            origin = ov[0]
    xy = align(gtv, origin)
    xy[~ok] = np.nan
    err = np.linalg.norm(xy - refv[:, :2], axis=1)
    pairs = ok[:-1] & ok[1:]
    # Integrate only adjacent valid samples. Do not bridge occlusions.
    iae = trapezoid(np.where(ok, err, 0.0), x=np.r_[0.0, np.cumsum(np.diff(t) * pairs)])
    def rms(x):
        return float(np.sqrt(np.mean(np.square(x))))
    result = dict(rmse_m=rms(err[ok]), max_m=float(np.nanmax(err)), iae_m_s=float(iae),
                  coverage=float(ok.mean()), duration_s=float(end-start), gt_offset_s=offset)
    odom_err = {}
    for key in ("/odom", "/odom/raw"):
        if data.get(key):
            vals, valid = sample(poses(data[key]), t)
            valid &= ok
            if valid[0] and valid[-1] and valid.mean() >= 0.95:
                e = np.linalg.norm(align(vals, origin) - xy, axis=1)
                odom_err[key] = (e, valid)
                result[key] = dict(rmse_m=rms(e[valid]), final_drift_m=float(e[-1]), coverage=float(valid.mean()))
    if len(odom_err) == 2:
        a, b = odom_err["/odom"], odom_err["/odom/raw"]
        valid = a[1] & b[1]
        baseline = rms(b[0][valid])
        result["odom_rmse_reduction_pct"] = 100*(1-rms(a[0][valid])/baseline) if baseline > 1e-9 else None
    lat = [m.data for stamp, m in data.get(LAT, []) if start <= stamp <= end and np.isfinite(m.data)]
    result["latency_ms"] = dict(count=len(lat), median=float(np.median(lat)),
                                p95=float(np.percentile(lat, 95)), max=float(max(lat))) if lat else None
    return result, (t-start, xy[:, 0], xy[:, 1], refv[:, 0], refv[:, 1], err)


def score_bag(path, gt_topic, gt_path=None, offset=0.0):
    data = read_ros2_bag_topics(path, [REF, "/odom", "/odom/raw", LAT, gt_topic])
    if gt_path:
        data[gt_topic] = read_ros2_bag_topics(gt_path, [gt_topic])[gt_topic]
    return evaluate(data, gt_topic, offset)


def main():
    p = argparse.ArgumentParser(description="Score complete A/B trials on a common 50 Hz grid.")
    for key in ("nocomp", "comp"):
        p.add_argument(f"--{key}-bag", required=True)
        p.add_argument(f"--{key}-gt-bag")
        p.add_argument(f"--{key}-gt-offset", type=float, help="Seconds subtracted from camera stamps")
    p.add_argument("--gt-topic", default="/gt/pose")
    p.add_argument("--out", default="closed_loop_ab_result.png")
    args = p.parse_args()
    results, traces = {}, []
    for key in ("nocomp", "comp"):
        gtpath = getattr(args, key+"_gt_bag")
        offset = getattr(args, key+"_gt_offset")
        if gtpath and offset is None:
            p.error("Specify verified --"+key+"-gt-offset for a separate bag (0 for synchronized clocks)")
        results[key], trace = score_bag(getattr(args, key+"_bag"), args.gt_topic, gtpath, offset or 0.)
        traces.append(trace)
    (t_no, x_no, y_no, xr_no, yr_no, ep_no), (t_cp, x_cp, y_cp, xr_cp, yr_cp, ep_cp) = traces
    if abs(t_no[-1] - t_cp[-1]) > 0.1:
        raise ValueError("Mismatched trial durations. Check for incomplete trials.")
    # Same prescribed path modulo the starting pose.
    def canonical(x, y):
        z = (x - x[0]) + 1j*(y - y[0])
        return z * np.exp(-1j*np.angle(z[1]))
    if np.max(np.abs(canonical(xr_no, yr_no)
                     - np.interp(t_no, t_cp, canonical(xr_cp, yr_cp)))) > 0.03:
        raise ValueError("Reference paths differ. Do not compare different tasks.")
    rmse_no, rmse_cp = results["nocomp"]["rmse_m"], results["comp"]["rmse_m"]
    drop = (1 - rmse_cp/rmse_no)*100 if rmse_no > 1e-9 else None
    results["rmse_reduction_pct"] = drop
    report = json.dumps(results, indent=2, allow_nan=False)
    print(report)
    Path(args.out).parent.mkdir(exist_ok=True, parents=True)
    Path(args.out).with_suffix(".json").write_text(report)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8), dpi=220)
    # Display each trajectory in its own initial reference frame.
    def rotate(x, y, xr, yr):
        z = ((x - xr[0]) + 1j*(y - yr[0])) * np.exp(-1j*np.angle((xr[1]-xr[0])+1j*(yr[1]-yr[0])))
        return z.real, z.imag
    x_no, y_no = rotate(x_no, y_no, xr_no, yr_no)
    x_cp, y_cp = rotate(x_cp, y_cp, xr_cp, yr_cp)
    xr_cp, yr_cp = rotate(xr_cp, yr_cp, xr_cp, yr_cp)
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
    ax2.set_title(f"Tracking Error (RMSE Drop: {drop:.1f}%)" if drop is not None else "Tracking Error")

    fig.tight_layout()
    fig.savefig(Path(args.out), dpi=220)
    plt.close(fig)
    print(f"Saved A/B figure to {args.out}")


if __name__ == "__main__":
    main()
