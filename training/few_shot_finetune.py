#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 5 Outdoor Large-Chassis Few-Shot Fine-Tuning (3~5 min outdoor RTK data).

Freezes or uses low-LR on the indoor-pretrained GRU backbone and fine-tunes the readout head
+ GRU on a small outdoor CSV dataset, then exports an outdoor-adapted FP32 ONNX model.
"""

import argparse
import json
from pathlib import Path

import torch

from models import IMUGRUSlipNet, IMUGRUStepWrapper, slip_weighted_loss
from train_and_export import load_csv_episodes, make_windows


def main() -> None:
    p = argparse.ArgumentParser(description="Few-shot fine-tune indoor GRU on outdoor RTK data.")
    p.add_argument("--indoor-ckpt", required=True, help="Path to pretrained PyTorch state_dict (.pt) or train fresh")
    p.add_argument("--scaler", required=True, help="Path to indoor scaler.json")
    p.add_argument("--outdoor-dir", required=True, help="Directory with 3~5 min outdoor CSVs")
    p.add_argument("--outdoor-track-width", type=float, default=0.650)
    p.add_argument("--out-onnx", default="artifacts/gru_outdoor_finetuned.onnx")
    p.add_argument("--epochs", type=int, default=40)
    args = p.parse_args()

    scaler = json.loads(Path(args.scaler).read_text(encoding="utf-8"))
    import numpy as np
    gru_mean = np.asarray(scaler["gru_mean"], dtype=np.float32)
    gru_std = np.asarray(scaler["gru_std"], dtype=np.float32)

    eps = load_csv_episodes(Path(args.outdoor_dir), track_width_m=args.outdoor_track_width)
    X_ft, Y_ft, M_ft = make_windows(eps, "x_gru", gru_mean, gru_std, seq_len=128, stride=16, use_mirror=True)

    model = IMUGRUSlipNet(in_dim=10, hidden_dim=int(scaler["gru_hidden_dim"]), y_dim=3)
    if Path(args.indoor_ckpt).exists():
        model.load_state_dict(torch.load(args.indoor_ckpt, map_location="cpu"))

    # Differential LR: gentle backbone adaptation + fast linear readout adaptation
    opt = torch.optim.Adam([
        {"params": model.gru.parameters(), "lr": 5e-4},
        {"params": model.head.parameters(), "lr": 3e-3},
    ])
    X_t, Y_t, M_t = torch.from_numpy(X_ft), torch.from_numpy(Y_ft), torch.from_numpy(M_ft)
    model.train()
    for _ in range(args.epochs):
        opt.zero_grad()
        pred, _ = model(X_t)
        loss = slip_weighted_loss(pred, Y_t, M_t, alpha=3.0, beta_weight=2.0)
        loss.backward()
        opt.step()
    model.eval()

    step_wrap = IMUGRUStepWrapper(model).eval()
    torch.onnx.export(
        step_wrap,
        (torch.zeros(1, 1, 10), torch.zeros(1, 1, model.hidden_dim)),
        args.out_onnx,
        input_names=["x_step", "h_prev"],
        output_names=["slip_pred", "h_next"],
        opset_version=13,
    )
    print(f"Exported few-shot outdoor fine-tuned ONNX to {args.out_onnx} (final loss={loss.item():.5f})")


if __name__ == "__main__":
    main()
