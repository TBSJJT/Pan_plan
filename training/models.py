#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PyTorch Slip Parameter Estimation Models:
  1. NARXSlipNet   : Faithful Korayem et al. (2024) NARX baseline (20 hidden, tanh, d_u=3, d_y=3)
                     with Scheduled Sampling support & Parallel closed-loop rollout.
  2. IMUGRUSlipNet : Lightweight 1-layer GRU fusing 10-dim scale-independent wheel+IMU physical
                     residuals, supporting both sequence training and O(1) single-step ONNX export.
"""

from typing import Tuple

import torch
import torch.nn as nn


class NARXSlipNet(nn.Module):
    """Korayem et al. (2024) single-hidden-layer tanh NARX network (d_u=3, d_y=3, hidden=20)."""

    def __init__(self, u_dim: int = 4, y_dim: int = 3, d_u: int = 3, d_y: int = 3, hidden_dim: int = 20) -> None:
        super().__init__()
        self.u_dim = u_dim
        self.y_dim = y_dim
        self.d_u = d_u
        self.d_y = d_y
        in_dim = d_u * u_dim + d_y * y_dim
        self.net = nn.Sequential(
            nn.Linear(in_dim, hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, y_dim),
        )

    def forward(self, feat: torch.Tensor) -> torch.Tensor:
        """Single-step forward for ONNX export: feat [B, d_u*u_dim + d_y*y_dim] -> y_pred [B, 3]."""
        return self.net(feat)

    def rollout(
        self,
        u_seq: torch.Tensor,
        y_true: torch.Tensor = None,
        teacher_forcing_prob: float = 0.0,
    ) -> torch.Tensor:
        """
        Sequence rollout supporting Series-Parallel (p=1.0), Scheduled Sampling (0<p<1),
        and pure Parallel closed-loop deployment (p=0.0, y_true=None).
        u_seq: [B, T, u_dim], y_true: [B, T, y_dim] or None -> returns y_hat [B, T, y_dim].
        """
        B, T, _ = u_seq.shape
        device = u_seq.device
        y_hist = torch.zeros(B, self.d_y, self.y_dim, device=device, dtype=u_seq.dtype)
        u_pad = torch.cat([torch.zeros(B, self.d_u - 1, self.u_dim, device=device, dtype=u_seq.dtype), u_seq], dim=1)

        preds = []
        for t in range(T):
            # u(t), u(t-1), ..., u(t-d_u+1)
            u_win = u_pad[:, t : t + self.d_u, :].flip(dims=[1]).reshape(B, -1)
            y_win = y_hist.reshape(B, -1)
            y_hat_t = self.net(torch.cat([u_win, y_win], dim=-1))
            y_hat_clamped = torch.clamp(y_hat_t, -0.90, 0.90)
            preds.append(y_hat_t)

            if y_true is not None and teacher_forcing_prob > 0.0:
                if teacher_forcing_prob >= 1.0:
                    fb = y_true[:, t, :]
                else:
                    use_gt = (torch.rand(B, 1, device=device) < teacher_forcing_prob).to(u_seq.dtype)
                    fb = use_gt * y_true[:, t, :] + (1.0 - use_gt) * y_hat_clamped.detach()
            else:
                fb = y_hat_clamped

            # Shift feedback buffer: newest at index 0
            y_hist = torch.cat([fb.unsqueeze(1), y_hist[:, :-1, :]], dim=1)

        return torch.stack(preds, dim=1)


class IMUGRUSlipNet(nn.Module):
    """Lightweight 1-layer GRU fusing dimensionless wheel + IMU physical residuals."""

    def __init__(self, in_dim: int = 10, hidden_dim: int = 32, y_dim: int = 3) -> None:
        super().__init__()
        self.in_dim = in_dim
        self.hidden_dim = hidden_dim
        self.y_dim = y_dim
        self.gru = nn.GRU(input_size=in_dim, hidden_size=hidden_dim, num_layers=1, batch_first=True)
        self.head = nn.Linear(hidden_dim, y_dim)

    def forward(self, x_seq: torch.Tensor, h0: torch.Tensor = None) -> Tuple[torch.Tensor, torch.Tensor]:
        """Sequence or single-step forward: x_seq [B, T, 10], h0 [1, B, H] -> (y [B, T, 3], h_n [1, B, H])."""
        out, h_n = self.gru(x_seq, h0)
        y = self.head(out)
        return y, h_n


class IMUGRUStepWrapper(nn.Module):
    """ONNX-friendly single-step streaming wrapper for RK3588 50 Hz inference."""

    def __init__(self, core: IMUGRUSlipNet) -> None:
        super().__init__()
        self.core = core

    def forward(self, x_step: torch.Tensor, h_prev: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        # x_step: [1, 1, 10], h_prev: [1, 1, 32] -> y_step: [1, 3], h_next: [1, 1, 32]
        y_seq, h_next = self.core(x_step, h_prev)
        return y_seq[:, 0, :], h_next


def slip_weighted_loss(
    y_pred: torch.Tensor,
    y_true: torch.Tensor,
    mask: torch.Tensor,
    alpha: float = 3.0,
    beta_weight: float = 2.0,
) -> torch.Tensor:
    """
    Slip-magnitude weighted MSE loss: w(s) = 1 + alpha * |s|.
    Prevents high-slip regimes from being drowned out by abundant low-slip driving frames.
    """
    err2 = (y_pred - y_true) ** 2
    w_sr = 1.0 + alpha * torch.abs(y_true[..., 0])
    w_sl = 1.0 + alpha * torch.abs(y_true[..., 1])
    w_bt = beta_weight * (1.0 + alpha * torch.abs(y_true[..., 2]))

    weighted = w_sr * err2[..., 0] + w_sl * err2[..., 1] + w_bt * err2[..., 2]
    m = mask.to(y_pred.dtype)
    return (weighted * m).sum() / torch.clamp(m.sum(), min=1.0)
