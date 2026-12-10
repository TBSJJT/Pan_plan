#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Train NARX Baseline (Korayem 2024) + Scale-Independent IMU-Residual GRU,
evaluate in strict online closed-loop mode (indoor + zero-shot outdoor),
export FP32 ONNX models, verify PyTorch-vs-ORT equivalence, and benchmark CPU latency.

Usage:
  ~/.venvs/rknn_env/bin/python train_and_export.py --data-dir data_synth --out-dir artifacts
"""

import argparse
import csv
import json
from pathlib import Path
import time
from typing import Dict, List, Tuple

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None
import numpy as np
import onnxruntime as ort
import torch

from features import compute_dimensionless_features, mirror_augment
from models import IMUGRUSlipNet, IMUGRUStepWrapper, NARXSlipNet, slip_weighted_loss


def load_csv_episodes(folder: Path, track_width_m: float, dt: float = 0.02) -> List[Dict[str, np.ndarray]]:
    episodes = []
    for csv_path in sorted(folder.glob("*.csv")):
        rows = []
        with csv_path.open("r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                rows.append(row)
        if len(rows) < 20:
            continue
        arr = {k: np.array([float(r[k]) for r in rows], dtype=np.float32) for k in rows[0].keys()}
        u_narx, x_gru = compute_dimensionless_features(
            arr["v_lf"], arr["v_rf"], arr["v_lb"], arr["v_rb"],
            arr["ax_imu"], arr["ay_imu"], arr["wz_imu"],
            dt=dt, track_width_m=track_width_m,
        )
        y = np.stack([arr["s_r"], arr["s_l"], arr["beta_rad"]], axis=-1).astype(np.float32)
        mask = (arr["moving"] > 0.5).astype(np.float32)
        episodes.append({"name": csv_path.stem, "t": arr["t_sec"], "u_narx": u_narx, "x_gru": x_gru, "y": y, "mask": mask})
    return episodes


def fit_scaler(arrays: List[np.ndarray]) -> Tuple[np.ndarray, np.ndarray]:
    cat = np.concatenate(arrays, axis=0)
    mean = cat.mean(axis=0).astype(np.float32)
    std = np.maximum(cat.std(axis=0), 1e-4).astype(np.float32)
    return mean, std


def make_windows(
    episodes: List[Dict[str, np.ndarray]],
    key: str,
    mean: np.ndarray,
    std: np.ndarray,
    seq_len: int = 128,
    stride: int = 32,
    use_mirror: bool = True,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    xs, ys, ms = [], [], []
    for ep in episodes:
        u_raw, x_raw, y_raw, m_raw = ep["u_narx"], ep["x_gru"], ep["y"], ep["mask"]
        pairs = [(u_raw, x_raw, y_raw, m_raw)]
        if use_mirror:
            u_m, x_m, y_m = mirror_augment(u_raw, x_raw, y_raw)
            pairs.append((u_m, x_m, y_m, m_raw))
        for u_cur, x_cur, y_cur, m_cur in pairs:
            feat = (u_cur if key == "u_narx" else x_cur)
            feat_n = (feat - mean) / std
            T = len(feat_n)
            for s in range(0, max(1, T - seq_len + 1), stride):
                e = s + seq_len
                if e > T:
                    break
                xs.append(feat_n[s:e])
                ys.append(y_cur[s:e])
                ms.append(m_cur[s:e])
    return np.asarray(xs, dtype=np.float32), np.asarray(ys, dtype=np.float32), np.asarray(ms, dtype=np.float32)


def train_narx(
    X_tr: np.ndarray, Y_tr: np.ndarray, M_tr: np.ndarray, epochs: int = 120, lr: float = 8e-3
) -> NARXSlipNet:
    torch.manual_seed(42)
    model = NARXSlipNet(u_dim=4, y_dim=3, d_u=3, d_y=3, hidden_dim=20)
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)

    X_t = torch.from_numpy(X_tr)
    Y_t = torch.from_numpy(Y_tr)
    M_t = torch.from_numpy(M_tr)
    batch_size = 64

    model.train()
    for ep in range(epochs):
        # Scheduled Sampling: 1.0 (Series-Parallel) -> 0.15 (nearly Parallel) to prevent closed-loop divergence!
        tf_prob = max(0.15, 1.0 - 0.85 * (ep / max(1, epochs - 1)))
        perm = torch.randperm(len(X_t))
        for i in range(0, len(X_t), batch_size):
            idx = perm[i : i + batch_size]
            opt.zero_grad()
            pred = model.rollout(X_t[idx], y_true=Y_t[idx], teacher_forcing_prob=tf_prob)
            loss = slip_weighted_loss(pred, Y_t[idx], M_t[idx], alpha=3.0, beta_weight=2.0)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
        sched.step()
    model.eval()
    return model


def train_gru(
    X_tr: np.ndarray, Y_tr: np.ndarray, M_tr: np.ndarray, epochs: int = 140, lr: float = 5e-3
) -> IMUGRUSlipNet:
    torch.manual_seed(42)
    model = IMUGRUSlipNet(in_dim=10, hidden_dim=32, y_dim=3)
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)

    X_t = torch.from_numpy(X_tr)
    Y_t = torch.from_numpy(Y_tr)
    M_t = torch.from_numpy(M_tr)
    batch_size = 64

    model.train()
    for _ in range(epochs):
        perm = torch.randperm(len(X_t))
        for i in range(0, len(X_t), batch_size):
            idx = perm[i : i + batch_size]
            opt.zero_grad()
            pred, _ = model(X_t[idx])
            loss = slip_weighted_loss(pred, Y_t[idx], M_t[idx], alpha=3.0, beta_weight=2.0)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
        sched.step()
    model.eval()
    return model


def evaluate_models(
    episodes: List[Dict[str, np.ndarray]],
    narx: NARXSlipNet,
    gru: IMUGRUSlipNet,
    narx_mean: np.ndarray,
    narx_std: np.ndarray,
    gru_mean: np.ndarray,
    gru_std: np.ndarray,
) -> Tuple[Dict[str, float], List[Dict[str, np.ndarray]]]:
    narx_preds, gru_preds, trues, masks = [], [], [], []
    rollouts = []
    with torch.no_grad():
        for ep in episodes:
            u_n = ((ep["u_narx"] - narx_mean) / narx_std)[None, ...]
            x_n = ((ep["x_gru"] - gru_mean) / gru_std)[None, ...]
            # Strict Parallel closed-loop rollout for NARX (no ground truth fed back!)
            yn = narx.rollout(torch.from_numpy(u_n), y_true=None, teacher_forcing_prob=0.0)[0].numpy()
            yg, _ = gru(torch.from_numpy(x_n))
            yg = yg[0].numpy()

            narx_preds.append(yn)
            gru_preds.append(yg)
            trues.append(ep["y"])
            masks.append(ep["mask"] > 0.5)
            rollouts.append({"name": ep["name"], "t": ep["t"], "y_true": ep["y"], "y_narx": yn, "y_gru": yg})

    yt = np.concatenate(trues, axis=0)
    yn = np.concatenate(narx_preds, axis=0)
    yg = np.concatenate(gru_preds, axis=0)
    mk = np.concatenate(masks, axis=0)

    def _metrics(yp: np.ndarray, prefix: str) -> Dict[str, float]:
        err = yp[mk] - yt[mk]
        rmse_sr = float(np.sqrt(np.mean(err[:, 0] ** 2)))
        rmse_sl = float(np.sqrt(np.mean(err[:, 1] ** 2)))
        rmse_beta_deg = float(np.degrees(np.sqrt(np.mean(err[:, 2] ** 2))))
        # High-slip regime (|s_r| >= 0.30 or |s_l| >= 0.30)
        hi = mk & ((np.abs(yt[:, 0]) >= 0.30) | (np.abs(yt[:, 1]) >= 0.30))
        rmse_hi = float(np.sqrt(np.mean((yp[hi, :2] - yt[hi, :2]) ** 2))) if np.any(hi) else 0.0
        return {
            f"{prefix}_rmse_sr": rmse_sr,
            f"{prefix}_rmse_sl": rmse_sl,
            f"{prefix}_rmse_s_avg": 0.5 * (rmse_sr + rmse_sl),
            f"{prefix}_rmse_beta_deg": rmse_beta_deg,
            f"{prefix}_high_slip_rmse": rmse_hi,
        }

    out = {}
    out.update(_metrics(yn, "narx"))
    out.update(_metrics(yg, "gru"))
    return out, rollouts


def export_and_benchmark_onnx(
    narx: NARXSlipNet,
    gru: IMUGRUSlipNet,
    out_dir: Path,
) -> Dict[str, float]:
    out_dir.mkdir(parents=True, exist_ok=True)
    narx_path = out_dir / "narx_baseline.onnx"
    gru_path = out_dir / "gru_imu_slip.onnx"

    # 1. Export NARX single-step
    dummy_narx = torch.zeros(1, 21, dtype=torch.float32)
    torch.onnx.export(
        narx,
        dummy_narx,
        str(narx_path),
        input_names=["narx_feat"],
        output_names=["slip_pred"],
        opset_version=13,
    )

    # 2. Export GRU streaming single-step
    gru_step = IMUGRUStepWrapper(gru).eval()
    dummy_x = torch.zeros(1, 1, 10, dtype=torch.float32)
    dummy_h = torch.zeros(1, 1, gru.hidden_dim, dtype=torch.float32)
    torch.onnx.export(
        gru_step,
        (dummy_x, dummy_h),
        str(gru_path),
        input_names=["x_step", "h_prev"],
        output_names=["slip_pred", "h_next"],
        opset_version=13,
    )

    # 3. Verify numerical equivalence & benchmark single-frame CPU latency (FP32)
    sess_opts = ort.SessionOptions()
    sess_opts.intra_op_num_threads = 1
    sess_narx = ort.InferenceSession(str(narx_path), sess_opts, providers=["CPUExecutionProvider"])
    sess_gru = ort.InferenceSession(str(gru_path), sess_opts, providers=["CPUExecutionProvider"])

    rng = np.random.default_rng(123)
    test_narx_np = rng.standard_normal((1, 21)).astype(np.float32)
    with torch.no_grad():
        pt_n = narx(torch.from_numpy(test_narx_np)).numpy()
    ort_n = sess_narx.run(None, {"narx_feat": test_narx_np})[0]
    narx_max_diff = float(np.max(np.abs(pt_n - ort_n)))

    test_x_np = rng.standard_normal((1, 1, 10)).astype(np.float32)
    test_h_np = rng.standard_normal((1, 1, gru.hidden_dim)).astype(np.float32)
    with torch.no_grad():
        pt_g, pt_h = gru_step(torch.from_numpy(test_x_np), torch.from_numpy(test_h_np))
        pt_g, pt_h = pt_g.numpy(), pt_h.numpy()
    ort_g, ort_h = sess_gru.run(None, {"x_step": test_x_np, "h_prev": test_h_np})
    gru_max_diff = float(max(np.max(np.abs(pt_g - ort_g)), np.max(np.abs(pt_h - ort_h))))

    # Latency benchmark (2000 single-frame steps)
    iters = 2000
    t0 = time.perf_counter()
    for _ in range(iters):
        sess_narx.run(None, {"narx_feat": test_narx_np})
    narx_ms = (time.perf_counter() - t0) * 1000.0 / iters

    h_cur = test_h_np.copy()
    t0 = time.perf_counter()
    for _ in range(iters):
        _, h_cur = sess_gru.run(None, {"x_step": test_x_np, "h_prev": h_cur})
    gru_ms = (time.perf_counter() - t0) * 1000.0 / iters

    assert narx_max_diff < 1e-5, f"NARX ONNX mismatch: {narx_max_diff}"
    assert gru_max_diff < 1e-5, f"GRU ONNX mismatch: {gru_max_diff}"

    return {
        "narx_onnx_max_diff": narx_max_diff,
        "gru_onnx_max_diff": gru_max_diff,
        "narx_cpu_latency_ms": narx_ms,
        "gru_cpu_latency_ms": gru_ms,
        "narx_size_kb": narx_path.stat().st_size / 1024.0,
        "gru_size_kb": gru_path.stat().st_size / 1024.0,
    }


def plot_eval(indoor_ep: Dict[str, np.ndarray], outdoor_ep: Dict[str, np.ndarray], save_path: Path) -> None:
    np.savez(save_path.with_suffix('.npz'), t_in=indoor_ep['t'], yt_in=indoor_ep['y_true'], yn_in=indoor_ep['y_narx'], yg_in=indoor_ep['y_gru'], t_out=outdoor_ep['t'], yt_out=outdoor_ep['y_true'], yn_out=outdoor_ep['y_narx'], yg_out=outdoor_ep['y_gru'])
    if plt is None:
        return
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.6), dpi=220)

    for row, (ep, tag) in enumerate([(indoor_ep, "Indoor Split-Mu / High-Slip Test"), (outdoor_ep, "Zero-Shot Outdoor Large Chassis (2.44x Track)")]):
        t = ep["t"]
        axes[row, 0].plot(t, ep["y_true"][:, 0] * 100, "k-", lw=1.8, label="Ground Truth s_r")
        axes[row, 0].plot(t, ep["y_narx"][:, 0] * 100, "--", lw=1.4, label="NARX Baseline (Parallel)")
        axes[row, 0].plot(t, ep["y_gru"][:, 0] * 100, "-", lw=1.6, label="IMU-Residual GRU")
        axes[row, 0].set_ylabel("Right Slip s_r (%)")
        axes[row, 0].set_title(f"{tag} - Longitudinal Slip")
        axes[row, 0].grid(True, alpha=0.4)
        axes[row, 0].legend(fontsize=8)

        axes[row, 1].plot(t, np.degrees(ep["y_true"][:, 2]), "k-", lw=1.8, label="Ground Truth beta")
        axes[row, 1].plot(t, np.degrees(ep["y_narx"][:, 2]), "--", lw=1.4, label="NARX Baseline (Parallel)")
        axes[row, 1].plot(t, np.degrees(ep["y_gru"][:, 2]), "-", lw=1.6, label="IMU-Residual GRU")
        axes[row, 1].set_ylabel("Sideslip beta (deg)")
        axes[row, 1].set_title(f"{tag} - Sideslip Angle")
        axes[row, 1].grid(True, alpha=0.4)
        axes[row, 1].legend(fontsize=8)

    axes[1, 0].set_xlabel("Time (s)")
    axes[1, 1].set_xlabel("Time (s)")
    fig.tight_layout()
    fig.savefig(save_path, dpi=220)
    plt.close(fig)


def main() -> None:
    p = argparse.ArgumentParser(description="Train NARX & IMU-GRU slip estimators and export ONNX.")
    p.add_argument("--data-dir", default="data_synth", help="Directory containing train/, test_indoor/, test_outdoor_zeroshot/")
    p.add_argument("--out-dir", default="artifacts", help="Output directory for ONNX models & metrics")
    p.add_argument("--track-width", type=float, default=0.266, help="Indoor chassis track width [m]")
    p.add_argument("--outdoor-track-width", type=float, default=0.650, help="Outdoor chassis track width [m]")
    p.add_argument("--epochs", type=int, default=120)
    args = p.parse_args()

    base = Path(__file__).resolve().parent
    data_dir = Path(args.data_dir) if Path(args.data_dir).is_absolute() else base / args.data_dir
    out_dir = Path(args.out_dir) if Path(args.out_dir).is_absolute() else base / args.out_dir

    train_eps = load_csv_episodes(data_dir / "train", track_width_m=args.track_width)
    test_in_eps = load_csv_episodes(data_dir / "test_indoor", track_width_m=args.track_width)
    test_out_eps = load_csv_episodes(data_dir / "test_outdoor_zeroshot", track_width_m=args.outdoor_track_width)

    narx_mean, narx_std = fit_scaler([ep["u_narx"] for ep in train_eps])
    gru_mean, gru_std = fit_scaler([ep["x_gru"] for ep in train_eps])

    Xn_tr, Yn_tr, Mn_tr = make_windows(train_eps, "u_narx", narx_mean, narx_std, use_mirror=True)
    Xg_tr, Yg_tr, Mg_tr = make_windows(train_eps, "x_gru", gru_mean, gru_std, use_mirror=True)
    print(f"Training windows (with mirror augmentation): NARX={len(Xn_tr)}, GRU={len(Xg_tr)}")

    t0 = time.perf_counter()
    narx = train_narx(Xn_tr, Yn_tr, Mn_tr, epochs=args.epochs)
    print(f"Trained NARX baseline (20 hidden, tanh, d_u=3, d_y=3) in {time.perf_counter()-t0:.1f}s")

    t0 = time.perf_counter()
    gru = train_gru(Xg_tr, Yg_tr, Mg_tr, epochs=args.epochs + 20)
    print(f"Trained IMU-Residual GRU (1-layer, hidden=32) in {time.perf_counter()-t0:.1f}s")

    m_in, rolls_in = evaluate_models(test_in_eps, narx, gru, narx_mean, narx_std, gru_mean, gru_std)
    m_out, rolls_out = evaluate_models(test_out_eps, narx, gru, narx_mean, narx_std, gru_mean, gru_std)
    bench = export_and_benchmark_onnx(narx, gru, out_dir)
    torch.save(gru.state_dict(), out_dir / "gru_indoor_pretrained.pt")

    scaler_cfg = {
        "dt": 0.02,
        "narx_d_u": 3,
        "narx_d_y": 3,
        "narx_mean": narx_mean.tolist(),
        "narx_std": narx_std.tolist(),
        "gru_hidden_dim": gru.hidden_dim,
        "gru_mean": gru_mean.tolist(),
        "gru_std": gru_std.tolist(),
    }
    (out_dir / "scaler.json").write_text(json.dumps(scaler_cfg, indent=2), encoding="utf-8")

    summary = {"indoor_test": m_in, "outdoor_zeroshot": m_out, "onnx_benchmark": bench}
    (out_dir / "metrics.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    # Plot indoor split-mu (index 2 if present) & outdoor zero-shot
    in_pick = rolls_in[min(2, len(rolls_in) - 1)]
    plot_eval(in_pick, rolls_out[0], out_dir / "eval_slip_comparison.png")

    print("\n=== Phase 3 Evaluation Summary ===")
    print(f"[Indoor Test]    NARX: s_RMSE={m_in['narx_rmse_s_avg']:.4f}, hi_slip={m_in['narx_high_slip_rmse']:.4f}, beta={m_in['narx_rmse_beta_deg']:.2f} deg")
    print(f"                 GRU : s_RMSE={m_in['gru_rmse_s_avg']:.4f}, hi_slip={m_in['gru_high_slip_rmse']:.4f}, beta={m_in['gru_rmse_beta_deg']:.2f} deg")
    print(f"[Outdoor 0-Shot] NARX: s_RMSE={m_out['narx_rmse_s_avg']:.4f}, beta={m_out['narx_rmse_beta_deg']:.2f} deg")
    print(f"                 GRU : s_RMSE={m_out['gru_rmse_s_avg']:.4f}, beta={m_out['gru_rmse_beta_deg']:.2f} deg")
    print(f"[ONNX FP32 CPU]  NARX: {bench['narx_cpu_latency_ms']:.3f} ms/frame ({bench['narx_size_kb']:.1f} KB, diff={bench['narx_onnx_max_diff']:.2e})")
    print(f"                 GRU : {bench['gru_cpu_latency_ms']:.3f} ms/frame ({bench['gru_size_kb']:.1f} KB, diff={bench['gru_onnx_max_diff']:.2e})")


if __name__ == "__main__":
    main()
