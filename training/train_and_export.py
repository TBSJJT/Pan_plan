#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Train NARX Baseline (Korayem 2024) + Scale-Independent IMU-Residual GRU,
evaluate in strict online closed-loop mode (indoor + zero-shot outdoor),
export FP32 ONNX models, verify PyTorch-vs-ORT equivalence, and benchmark CPU latency.

Usage:
  ~/.venvs/rknn_env/bin/python train_and_export.py --data-dir data_synth --out-dir artifacts

【中文说明】训练主脚本，完整流程：
  1. 读取 train/ val/ test_indoor/ test_outdoor_zeroshot/ 下的 50 Hz CSV（每个 CSV 是一段独立录制）
  2. 计算无量纲特征 + 用统一公式重新生成滑移率标签和有效性 mask
  3. 只在训练集上拟合标准化均值/方差（避免数据泄露）
  4. 切 128 帧滑窗 + 镜像增强，分别训练 NARX 基线与 IMU-GRU
  5. 在验证/室内测试/室外零样本测试集上以“严格在线”方式评估
  6. 导出单步 ONNX，校验 PyTorch 与 ONNX Runtime 数值一致，并测 CPU 单帧延迟
  7. 写出 scaler.json（部署端需要的标准化参数+几何参数+模型哈希）和 metrics.json
"""

import argparse
import csv
import json
import hashlib
# 注意导入顺序：extract_bag_to_csv 在导入时会把 src/delivery_base 加入 sys.path，
# 下一行的 delivery_base.slip 才能在没有 source ROS 环境的 venv 中被找到
from extract_bag_to_csv import compute_ground_truth_slip
from delivery_base.slip import SCHEMA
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


def load_csv_episodes(folder: Path, track_width_m: float, dt: float = 0.02, skid_chi: float = 1.0,
                      wheel_radius_m: float = None, require_v2: bool = False) -> List[Dict[str, np.ndarray]]:
    """读取一个目录下所有 CSV，每个文件作为一个 episode。

    返回的每个 episode 字典包含：
      u_narx [T,4]、x_gru [T,10]：无量纲特征
      y [T,3]：标签 (s_r, s_l, beta)；mask [T,3]：各标签通道是否有效
    require_v2=True（真实数据模式）会强制检查 CSV 是用 v2 标签定义提取的，
    且 CSV 中记录的轮半径/轮距与命令行参数一致。
    """
    episodes = []
    for csv_path in sorted(folder.glob("*.csv")):
        rows = []
        with csv_path.open("r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                rows.append(row)
        if len(rows) < 20:
            raise ValueError(f"Too few samples: {csv_path}")
        arr = {k: np.array([float(r[k]) for r in rows], dtype=np.float32) for k in rows[0].keys()}
        # ---- 数据质量门禁：有 NaN/Inf、时间轴不是连续 50 Hz、标签版本或几何不匹配则直接报错 ----
        if not all(np.all(np.isfinite(a)) for a in arr.values()):
            raise ValueError(f"Non-finite values: {csv_path}")
        if not np.allclose(np.diff(arr["t_sec"].astype(float)), dt, atol=2e-4):
            raise ValueError(f"Expected continuous 50 Hz samples: {csv_path}")
        if require_v2 and np.any(arr.get("is_synthetic", 0) != 0):
            raise ValueError(f"Synthetic input cannot be deployed: {csv_path}")
        if require_v2 and not np.all(arr.get("label_version", 0) == 2):
            raise ValueError(f"Re-extract real data with v2 labels: {csv_path}")
        for key, expected in (("wheel_radius_m", wheel_radius_m), ("track_width_m", track_width_m)):
            if expected is not None and (key in arr or require_v2):
                if key not in arr or not np.allclose(arr[key], expected):
                    raise ValueError(f"{key} mismatch in {csv_path}")
        u_narx, x_gru = compute_dimensionless_features(
            arr["v_lf"], arr["v_rf"], arr["v_lb"], arr["v_rb"],
            arr["ax_imu"], arr["ay_imu"], arr["wz_imu"],
            dt=dt, track_width_m=track_width_m, skid_chi=skid_chi,
        )
        # Regenerate from measured speeds, including when reading older dry-run CSVs.
        # 不信任 CSV 里的 s_r/s_l/beta 列，统一用 delivery_base.slip 的公式重算，
        # 保证训练标签定义与在线控制器使用的滑移定义完全一致。
        # 输入：左右侧平均轮速（编码器）+ 俯拍相机真值 vx/vy/wz，半轮距 b = 2b/2
        sr, sl, beta, valid = compute_ground_truth_slip(
            (arr["v_rf"] + arr["v_rb"]) / 2, (arr["v_lf"] + arr["v_lb"]) / 2,
            arr["vx_gt"], arr["vy_gt"], arr["wz_gt"], track_width_m / 2)
        y = np.stack([sr, sl, beta], axis=1).astype(np.float32)
        mask = valid.astype(np.float32)
        episodes.append({"name": csv_path.stem, "t": arr["t_sec"], "u_narx": u_narx, "x_gru": x_gru, "y": y, "mask": mask})
    return episodes


def fit_scaler(arrays: List[np.ndarray]) -> Tuple[np.ndarray, np.ndarray]:
    """按特征维度计算 z-score 标准化参数（只用训练集），std 下限 1e-4 防止除零。"""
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
    """把变长 episode 切成定长滑窗，用于批量训练。

    key："u_narx" 或 "x_gru"，决定用哪套特征。
    seq_len=128 帧(2.56 s)，stride=32 帧(0.64 s)，相邻窗口 75% 重叠。
    返回 X [N,128,D]（已标准化）、Y [N,128,3]（标签不标准化）、M [N,128,3]。
    """
    xs, ys, ms = [], [], []
    for ep in episodes:
        u_raw, x_raw, y_raw, m_raw = ep["u_narx"], ep["x_gru"], ep["y"], ep["mask"]
        pairs = [(u_raw, x_raw, y_raw, m_raw)]
        if use_mirror:
            u_m, x_m, y_m = mirror_augment(u_raw, x_raw, y_raw)
            # 镜像后 s_r/s_l 互换，所以有效性 mask 的左右列也要跟着互换
            pairs.append((u_m, x_m, y_m, m_raw[:, [1, 0, 2]]))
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
    if not xs or not np.any(ms):
        raise ValueError(f"No valid training windows. Need at least {seq_len} consecutive samples.")
    return np.asarray(xs, dtype=np.float32), np.asarray(ys, dtype=np.float32), np.asarray(ms, dtype=np.float32)


def train_narx(
    X_tr: np.ndarray, Y_tr: np.ndarray, M_tr: np.ndarray, epochs: int = 120, lr: float = 8e-3,
    weighted=True, seed=42, du=3, dy=3
) -> NARXSlipNet:
    """训练 NARX 基线。Adam + 余弦退火学习率 + 梯度裁剪，关键是计划采样。"""
    torch.manual_seed(seed)
    model = NARXSlipNet(u_dim=4, y_dim=3, d_u=du, d_y=dy, hidden_dim=20)
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)

    X_t = torch.from_numpy(X_tr)
    Y_t = torch.from_numpy(Y_tr)
    M_t = torch.from_numpy(M_tr)
    batch_size = 64

    model.train()
    for ep in range(epochs):
        # Scheduled Sampling: 1.0 (Series-Parallel) -> 0.15 (nearly Parallel) to prevent closed-loop divergence!
        # 计划采样：喂真值的概率从 1.0 线性降到 0.15。前期靠真值快速学会映射，
        # 后期逐渐让模型适应“吃自己的预测”，缓解部署时闭环误差累积(exposure bias)
        tf_prob = max(0.15, 1.0 - 0.85 * (ep / max(1, epochs - 1)))
        perm = torch.randperm(len(X_t))
        for i in range(0, len(X_t), batch_size):
            idx = perm[i : i + batch_size]
            opt.zero_grad()
            pred = model.rollout(X_t[idx], y_true=Y_t[idx], teacher_forcing_prob=tf_prob, valid=M_t[idx])
            loss = slip_weighted_loss(pred, Y_t[idx], M_t[idx], alpha=3.0 if weighted else 0.0, beta_weight=2.0 if weighted else 1.0)
            loss.backward()
            # 梯度范数裁剪到 2.0，防止递归展开时梯度爆炸
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
        sched.step()
    model.eval()
    return model


def train_gru(
    X_tr: np.ndarray, Y_tr: np.ndarray, M_tr: np.ndarray, epochs: int = 140, lr: float = 5e-3,
    weighted=True, seed=42
) -> IMUGRUSlipNet:
    """训练 IMU-GRU。标准 seq-to-seq 监督：整窗前向一次，每个时间步都算加权 loss。
    注意：函数签名里 epochs 默认 140，但 main() 里会用 --epochs（默认 120）覆盖。
    """
    torch.manual_seed(seed)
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
            loss = slip_weighted_loss(pred, Y_t[idx], M_t[idx], alpha=3.0 if weighted else 0.0, beta_weight=2.0 if weighted else 1.0)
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
    """整段 episode 在线式评估：不切窗，从 0 状态一直跑到结束，模拟实车部署。

    指标：只在 mask 有效帧上计算 RMSE；high_slip_rmse 仅统计 |s|>=0.30 的高滑移帧。
    """
    narx_preds, gru_preds, trues, masks = [], [], [], []
    rollouts = []
    with torch.no_grad():
        for ep in episodes:
            u_n = ((ep["u_narx"] - narx_mean) / narx_std)[None, ...]
            x_n = ((ep["x_gru"] - gru_mean) / gru_std)[None, ...]
            # Strict Parallel closed-loop rollout for NARX (no ground truth fed back!)
            # NARX：纯闭环，只用自己的预测反馈；GRU：整段序列一次前向（等价于逐帧流式推理）
            yn = narx.rollout(torch.from_numpy(u_n), y_true=None, teacher_forcing_prob=0.0)[0].numpy()
            yg, _ = gru(torch.from_numpy(x_n))
            yg = yg[0].numpy()

            narx_preds.append(yn)
            gru_preds.append(yg)
            trues.append(ep["y"])
            masks.append(ep["mask"] > 0.5)
            rollouts.append({"name": ep["name"], "t": ep["t"], "y_true": ep["y"], "y_narx": yn, "y_gru": yg})

    if not episodes:
        raise ValueError("Missing evaluation episodes")
    yt = np.concatenate(trues, axis=0)
    yn = np.concatenate(narx_preds, axis=0)
    yg = np.concatenate(gru_preds, axis=0)
    mk = np.concatenate(masks, axis=0)

    def _metrics(yp: np.ndarray, prefix: str) -> Dict[str, float]:
        def rmse(error):
            return float(np.sqrt(np.mean(error ** 2))) if error.size else None

        e = yp - yt
        sr, sl = [rmse(e[mk[:, j], j]) for j in (0, 1)]
        hi = mk[:, :2] & (np.abs(yt[:, :2]) >= 0.30)
        return {
            f"{prefix}_rmse_sr": sr, f"{prefix}_rmse_sl": sl,
            f"{prefix}_rmse_s_avg": (sr + sl) / 2 if None not in (sr, sl) else None,
            f"{prefix}_rmse_beta_deg": rmse(np.degrees(e[mk[:, 2], 2])),
            f"{prefix}_high_slip_rmse": rmse(e[:, :2][hi]),
            "valid_counts": mk.sum(axis=0).tolist(), "high_slip_wheel_count": int(hi.sum()),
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
    """导出部署用的单步 ONNX（opset 13, FP32），并做两件事：
      1) 随机输入下对比 PyTorch 与 ONNX Runtime 输出，最大误差必须 < 1e-5；
      2) 单线程 CPU 跑 2000 次测平均单帧延迟（PC 上测得的值，RK3588 上会更慢）。
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    narx_path = out_dir / "narx_baseline.onnx"
    gru_path = out_dir / "gru_imu_slip.onnx"

    # 1. Export NARX single-step
    # 输入 narx_feat [1, 21] = [u(t),u(t-1),u(t-2), y(t-1),y(t-2),y(t-3)]，历史缓存由部署端维护
    dim = narx.d_u * narx.u_dim + narx.d_y * narx.y_dim
    dummy_narx = torch.zeros(1, dim, dtype=torch.float32)
    torch.onnx.export(
        narx,
        dummy_narx,
        str(narx_path),
        input_names=["narx_feat"],
        output_names=["slip_pred"],
        opset_version=13,
    )

    # 2. Export GRU streaming single-step
    # 输入 x_step [1,1,10] + h_prev [1,1,32]，输出 slip_pred [1,3] + h_next [1,1,32]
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
    test_narx_np = rng.standard_normal((1, dim)).astype(np.float32)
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


def plot_eval(indoor_ep, outdoor_ep, save_path):
    """保存室内/室外各第一个测试 episode 的预测曲线到 .npz，并调用 plot_eval.py 画图。"""
    arrays = {}
    for suffix, ep in (("in", indoor_ep), ("out", outdoor_ep)):
        if ep is not None:
            for k, name in zip(("t", "yt", "yn", "yg"), ("t", "y_true", "y_narx", "y_gru")):
                arrays[f"{k}_{suffix}"] = ep[name]
    np.savez(save_path.with_suffix(".npz"), **arrays)
    if plt is not None:
        from plot_eval import plot_file
        plot_file(save_path.with_suffix(".npz"))


def main():
    p = argparse.ArgumentParser(description="Train and compare NARX and GRU at 50 Hz")
    p.add_argument("--data-dir", default="data_synth")
    p.add_argument("--out-dir", default="artifacts_p0")
    p.add_argument("--track-width", type=float, default=0.266)     # 室内小车轮距 2b [m]
    p.add_argument("--wheel-radius", type=float, default=0.050)    # 室内小车轮半径 [m]
    p.add_argument("--skid-chi", type=float, default=1.0)          # 室内滑移转向系数
    p.add_argument("--outdoor-track-width", type=float, default=0.650)  # 室外大车轮距（仅用于零样本测试集）
    p.add_argument("--outdoor-chi", type=float, default=1.1)
    p.add_argument("--epochs", type=int, default=120)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--du", type=int, default=3)   # NARX 输入延迟阶数
    p.add_argument("--dy", type=int, default=3)   # NARX 输出反馈阶数
    p.add_argument("--mirror", action=argparse.BooleanOptionalAction, default=True)    # 是否镜像增强
    p.add_argument("--weighted", action=argparse.BooleanOptionalAction, default=True)  # 是否滑移加权 loss
    # dry-run=合成数据干跑；real=实车数据（会开启 v2 标签检查，且部署端只接受 real 导出的模型）
    p.add_argument("--data-source", choices=["dry-run", "real"], default="dry-run")
    args = p.parse_args()
    if any(not np.isfinite(v) or v <= 0 for v in (args.track_width, args.wheel_radius,
            args.skid_chi, args.outdoor_track_width, args.outdoor_chi, args.epochs, args.du, args.dy)):
        p.error("Geometry, epochs and delays must be positive")
    base = Path(__file__).resolve().parent
    data, out = base / args.data_dir, base / args.out_dir
    real = args.data_source == "real"
    splits = {}
    seen = set()
    # 依次加载四个划分；用文件 SHA256 去重，防止同一段录制同时出现在训练集和测试集
    # 室外测试集用大车几何参数算特征，但共用室内训练得到的标准化参数和模型（零样本迁移）
    for name in ("train", "val", "test_indoor", "test_outdoor_zeroshot"):
        outdoor = name.startswith("test_outdoor")
        folder = data / name
        for f in sorted(folder.glob("*.csv")):
            digest = hashlib.sha256(f.read_bytes()).hexdigest()
            if digest in seen:
                raise ValueError(f"Duplicate episode: {f}")
            seen.add(digest)
        splits[name] = load_csv_episodes(
            folder, args.outdoor_track_width if outdoor else args.track_width,
            skid_chi=args.outdoor_chi if outdoor else args.skid_chi,
            wheel_radius_m=None if outdoor else args.wheel_radius, require_v2=real)
    train = splits["train"]
    if not train or not splits["test_indoor"]:
        p.error("Need train/ and test_indoor/ with independent CSV recordings")
    # 标准化参数只用训练集拟合（未镜像的原始特征）
    nmean, nstd = fit_scaler([ep["u_narx"] for ep in train])
    gmean, gstd = fit_scaler([ep["x_gru"] for ep in train])
    common = dict(epochs=args.epochs, weighted=args.weighted, seed=args.seed)
    narx = train_narx(*make_windows(train, "u_narx", nmean, nstd, use_mirror=args.mirror),
                      du=args.du, dy=args.dy, **common)
    gru = train_gru(*make_windows(train, "x_gru", gmean, gstd, use_mirror=args.mirror), **common)
    summary, rolls = {"settings": vars(args)}, {}
    for name, key in (("val", "validation"), ("test_indoor", "indoor_test"),
                      ("test_outdoor_zeroshot", "outdoor_zeroshot")):
        if splits[name]:
            summary[key], rolls[key] = evaluate_models(splits[name], narx, gru, nmean, nstd, gmean, gstd)
    summary["onnx_benchmark"] = export_and_benchmark_onnx(narx, gru, out)
    torch.save(gru.state_dict(), out / "gru_indoor_pretrained.pt")  # 供 few_shot_finetune.py 微调使用
    # scaler.json 是部署端的“配套说明书”：标准化参数、几何参数、标签版本、数据来源、ONNX 哈希。
    # slip_estimator/provenance.py 在 require_real 模式下会逐项校验，任一不符就拒绝加载。
    scaler = dict(checkpoint_sha256=hashlib.sha256((out / "gru_indoor_pretrained.pt").read_bytes()).hexdigest(),
                  dt=0.02, label_schema=SCHEMA, data_source=args.data_source,
                  wheel_radius_m=args.wheel_radius, track_width_m=args.track_width,
                  skid_steer_chi=args.skid_chi, narx_d_u=args.du, narx_d_y=args.dy,
                  narx_mean=nmean.tolist(), narx_std=nstd.tolist(), gru_hidden_dim=gru.hidden_dim,
                  gru_mean=gmean.tolist(), gru_std=gstd.tolist(),
                  model_sha256={k: hashlib.sha256((out / f).read_bytes()).hexdigest()
                                for k, f in (("narx", "narx_baseline.onnx"), ("gru", "gru_imu_slip.onnx"))})
    (out / "scaler.json").write_text(json.dumps(scaler, indent=2, allow_nan=False))
    metrics = json.dumps(summary, indent=2, allow_nan=False)
    (out / "metrics.json").write_text(metrics)
    plot_eval(rolls["indoor_test"][0], rolls.get("outdoor_zeroshot", [None])[0],
              out / "eval_slip_comparison.png")
    print(metrics)


if __name__ == "__main__":
    main()
