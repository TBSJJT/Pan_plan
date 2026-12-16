#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot NARX vs IMU-GRU slip estimation comparison from eval_slip_comparison.npz."""

from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main() -> None:
    npz_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "artifacts/eval_slip_comparison.npz"
    plot_file(npz_path)


def plot_file(npz_path):
    d = np.load(npz_path)
    pairs = [("in", "Indoor test")]
    if "t_out" in d:
        pairs.append(("out", "Outdoor zero-shot"))
    fig, axes = plt.subplots(len(pairs), 2, squeeze=False, figsize=(12.5, 3.8 * len(pairs)), dpi=200)
    for row, (suf, tag) in enumerate(pairs):
        t = d[f"t_{suf}"]
        yt, yn, yg = d[f"yt_{suf}"], d[f"yn_{suf}"], d[f"yg_{suf}"]
        axes[row, 0].plot(t, yt[:, 0] * 100, "k-", lw=1.8, label="Ground Truth s_r")
        axes[row, 0].plot(t, yn[:, 0] * 100, "--", lw=1.4, label="NARX Baseline (Parallel)")
        axes[row, 0].plot(t, yg[:, 0] * 100, "-", lw=1.6, label="IMU-Residual GRU")
        axes[row, 0].set_ylabel("Right Slip s_r (%)")
        axes[row, 0].set_title(f"{tag} - Longitudinal Slip")
        axes[row, 0].grid(True, alpha=0.4)
        axes[row, 0].legend(fontsize=8)

        axes[row, 1].plot(t, np.degrees(yt[:, 2]), "k-", lw=1.8, label="Ground Truth beta")
        axes[row, 1].plot(t, np.degrees(yn[:, 2]), "--", lw=1.4, label="NARX Baseline (Parallel)")
        axes[row, 1].plot(t, np.degrees(yg[:, 2]), "-", lw=1.6, label="IMU-Residual GRU")
        axes[row, 1].set_ylabel("Sideslip beta (deg)")
        axes[row, 1].set_title(f"{tag} - Sideslip Angle")
        axes[row, 1].grid(True, alpha=0.4)
        axes[row, 1].legend(fontsize=8)

    axes[-1, 0].set_xlabel("Time (s)")
    axes[-1, 1].set_xlabel("Time (s)")
    fig.tight_layout()
    out_png = npz_path.with_suffix(".png")
    fig.savefig(out_png, dpi=220)
    plt.close(fig)
    print(f"Saved evaluation plot to: {out_png}")


if __name__ == "__main__":
    main()
