#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 5 Outdoor Large-Chassis Few-Shot Fine-Tuning (3~5 min outdoor RTK data).

Freezes or uses low-LR on the indoor-pretrained GRU backbone and fine-tunes the readout head
+ GRU on a small outdoor CSV dataset, then exports an outdoor-adapted FP32 ONNX model.

【中文说明】室外大车少样本微调：
  加载室内预训练 GRU -> 用 3~5 分钟室外数据微调 -> 导出室外版 ONNX。
  标准化参数沿用室内 scaler.json（特征已无量纲化，分布大致可通用）。
  GRU 主干用小学习率(5e-4)轻微调整，线性读出头用大学习率(3e-3)快速适配。
  微调后单独写入室外几何、来源及 ONNX 的 SHA-256，保留室内标准化参数。
"""

import argparse
import json
import hashlib
import numpy as np
import onnxruntime as ort
from pathlib import Path

import torch

from models import IMUGRUSlipNet, IMUGRUStepWrapper, slip_weighted_loss
from train_and_export import load_csv_episodes, make_windows
from delivery_base.slip import SCHEMA


def main() -> None:
    p = argparse.ArgumentParser(description="Few-shot fine-tune indoor GRU on outdoor RTK data.")
    p.add_argument("--indoor-ckpt", required=True, help="Path to pretrained PyTorch state_dict (.pt)")
    p.add_argument("--scaler", required=True, help="Path to indoor scaler.json")
    p.add_argument("--outdoor-dir", required=True, help="Directory with 3~5 min outdoor CSVs")
    p.add_argument("--outdoor-track-width", type=float, default=0.650)
    p.add_argument("--outdoor-chi", type=float, default=1.1)
    p.add_argument("--out-onnx", default="artifacts_outdoor/gru_outdoor_finetuned.onnx")
    p.add_argument("--epochs", type=int, default=40)
    p.add_argument("--outdoor-wheel-radius", type=float, default=0.140)
    p.add_argument("--data-source", choices=["real", "dry-run"], default="dry-run")
    args = p.parse_args()
    out = Path(args.out_onnx).resolve()
    manifest = out.with_name("scaler.json")
    checkpoint = Path(args.indoor_ckpt)
    if out.suffix != ".onnx" or manifest == Path(args.scaler).resolve() or out == checkpoint.resolve():
        p.error("Use a separate outdoor directory with a .onnx filename")
    if args.epochs < 1 or any(not np.isfinite(x) or x <= 0 for x in
            (args.outdoor_track_width, args.outdoor_wheel_radius, args.outdoor_chi)):
        p.error("Invalid geometry or epoch count")
    real = args.data_source == "real"

    scaler = json.loads(Path(args.scaler).read_text(encoding="utf-8"))
    if scaler.get("label_schema") != SCHEMA or scaler.get("dt") != 0.02:
        p.error("Expected a v2 50 Hz indoor export")
    if real and scaler.get("data_source") != "real":
        p.error("Real deployment requires real indoor and outdoor data")
    digest = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    if scaler.get("checkpoint_sha256") not in (None, digest):
        p.error("Indoor checkpoint and scaler mismatch")
    if real and not scaler.get("checkpoint_sha256"):
        p.error("Re-export the indoor checkpoint with its hash before real deployment")
    gru_mean = np.asarray(scaler["gru_mean"], dtype=np.float32)
    gru_std = np.asarray(scaler["gru_std"], dtype=np.float32)

    eps = load_csv_episodes(Path(args.outdoor_dir), track_width_m=args.outdoor_track_width, skid_chi=args.outdoor_chi,
                            wheel_radius_m=args.outdoor_wheel_radius, require_v2=real)
    X_ft, Y_ft, M_ft = make_windows(eps, "x_gru", gru_mean, gru_std, seq_len=128, stride=16, use_mirror=True)

    model = IMUGRUSlipNet(in_dim=10, hidden_dim=int(scaler["gru_hidden_dim"]), y_dim=3)
    model.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))

    # Differential LR: gentle backbone adaptation + fast linear readout adaptation
    opt = torch.optim.Adam([
        {"params": model.gru.parameters(), "lr": 5e-4},
        {"params": model.head.parameters(), "lr": 3e-3},
    ])
    X_t, Y_t, M_t = torch.from_numpy(X_ft), torch.from_numpy(Y_ft), torch.from_numpy(M_ft)
    model.train()
    # 全批量(full-batch)训练：室外数据很少，每个 epoch 只做一次梯度更新
    for _ in range(args.epochs):
        opt.zero_grad()
        pred, _ = model(X_t)
        loss = slip_weighted_loss(pred, Y_t, M_t, alpha=3.0, beta_weight=2.0)
        loss.backward()
        opt.step()
    model.eval()

    out.parent.mkdir(parents=True, exist_ok=True)
    step_wrap = IMUGRUStepWrapper(model).eval()
    torch.onnx.export(
        step_wrap,
        (torch.zeros(1, 1, 10), torch.zeros(1, 1, model.hidden_dim)),
        str(out),
        input_names=["x_step", "h_prev"],
        output_names=["slip_pred", "h_next"],
        opset_version=13,
    )
    sess = ort.InferenceSession(str(out), providers=["CPUExecutionProvider"])
    x, h = X_t[:1, :1], torch.zeros(1, 1, model.hidden_dim)
    with torch.no_grad():
        for actual, ref in zip(sess.run(None, {"x_step": x.numpy(), "h_prev": h.numpy()}), step_wrap(x, h)):
            if not np.isfinite(actual).all():
                raise ValueError("Non-finite export")
            np.testing.assert_allclose(actual, ref.numpy(), atol=1e-5, rtol=1e-5)
    scaler.update(data_source=args.data_source, track_width_m=args.outdoor_track_width,
                  wheel_radius_m=args.outdoor_wheel_radius, skid_steer_chi=args.outdoor_chi,
                  parent_checkpoint_sha256=digest,
                  model_sha256={"gru": hashlib.sha256(out.read_bytes()).hexdigest()})
    scaler.pop("checkpoint_sha256", None)
    manifest.write_text(json.dumps(scaler, indent=2, allow_nan=False), encoding="utf-8")
    print(f"Exported {manifest} ({args.data_source})")
    print(f"Exported few-shot outdoor fine-tuned ONNX to {args.out_onnx} (final loss={loss.item():.5f})")


if __name__ == "__main__":
    main()
