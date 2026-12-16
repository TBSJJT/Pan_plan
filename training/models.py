#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PyTorch Slip Parameter Estimation Models:
  1. NARXSlipNet   : Adapted NARX baseline (20 hidden, tanh, d_u=3, d_y=3)
                     with Scheduled Sampling support & Parallel closed-loop rollout.
  2. IMUGRUSlipNet : Lightweight 1-layer GRU fusing 10-dim scale-independent wheel+IMU physical
                     residuals, supporting both sequence training and O(1) single-step ONNX export.

【中文说明】
  - NARXSlipNet：对照基线。输入 = 最近 d_u 帧轮速特征 + 最近 d_y 帧“自己的历史输出”，
    是一个带输出反馈的单隐层 MLP（外部输入非线性自回归）。
  - IMUGRUSlipNet：本项目提出的方法。输入 10 维“轮速 + IMU 物理残差”无量纲特征，
    用 GRU 隐状态记忆历史，不依赖自身输出反馈，因此不存在 NARX 闭环误差累积问题。
  二者输出均为 [s_r, s_l, beta]。
"""

from typing import Tuple

import torch
import torch.nn as nn


class NARXSlipNet(nn.Module):
    """Single-hidden-layer tanh NARX network (d_u=3, d_y=3, hidden=20)."""

    def __init__(self, u_dim: int = 4, y_dim: int = 3, d_u: int = 3, d_y: int = 3, hidden_dim: int = 20) -> None:
        super().__init__()
        self.u_dim = u_dim
        self.y_dim = y_dim
        self.d_u = d_u
        self.d_y = d_y
        in_dim = d_u * u_dim + d_y * y_dim
        # 默认 in_dim = 3*4 + 3*3 = 21，结构：21 -> 20(tanh) -> 3，参数仅 ~500 个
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
        valid: torch.Tensor = None,
    ) -> torch.Tensor:
        """
        Sequence rollout supporting Series-Parallel (p=1.0), Scheduled Sampling (0<p<1),
        and pure Parallel closed-loop deployment (p=0.0, y_true=None).
        u_seq: [B, T, u_dim], y_true: [B, T, y_dim] or None -> returns y_hat [B, T, y_dim].
        """
        # 三种模式（teacher_forcing_prob=p）：
        #   p=1  串并联(Series-Parallel)：反馈用真值 y_true，训练容易，但部署时拿不到真值；
        #   0<p<1 计划采样(Scheduled Sampling)：按概率 p 用真值，否则用自己的预测；
        #   p=0  并联/纯闭环(Parallel)：只用自己的预测反馈，与 RK3588 上部署一致。
        B, T, _ = u_seq.shape
        device = u_seq.device
        # y_hist[:, 0] 是最新的 y(t-1)，y_hist[:, d_y-1] 是最旧的 y(t-d_y)；初始为 0
        y_hist = torch.zeros(B, self.d_y, self.y_dim, device=device, dtype=u_seq.dtype)
        # 在序列前补 d_u-1 帧 0，保证 t=0 时也能取到完整的 d_u 帧窗口
        u_pad = torch.cat([torch.zeros(B, self.d_u - 1, self.u_dim, device=device, dtype=u_seq.dtype), u_seq], dim=1)

        preds = []
        for t in range(T):
            # u(t), u(t-1), ..., u(t-d_u+1)
            # flip 后最新帧在前，与部署端 deque.appendleft 的拼接顺序完全一致
            u_win = u_pad[:, t : t + self.d_u, :].flip(dims=[1]).reshape(B, -1)
            y_win = y_hist.reshape(B, -1)
            y_hat_t = self.net(torch.cat([u_win, y_win], dim=-1))
            # 反馈前限幅到物理可行范围，防止闭环发散；但 loss 仍用未限幅的 y_hat_t
            y_hat_clamped = torch.clamp(y_hat_t, -0.99, 1.0)
            preds.append(y_hat_t)

            if y_true is not None and teacher_forcing_prob > 0.0:
                if teacher_forcing_prob >= 1.0:
                    fb = y_true[:, t, :]
                else:
                    # 每个样本独立掷硬币决定本步反馈用真值还是预测值；
                    # 预测值做 detach：梯度不沿反馈链路回传（截断 BPTT，训练更稳定）
                    use_gt = (torch.rand(B, 1, device=device) < teacher_forcing_prob).to(u_seq.dtype)
                    fb = use_gt * y_true[:, t, :] + (1.0 - use_gt) * y_hat_clamped.detach()
            else:
                fb = y_hat_clamped

            if valid is not None:
                # 真值无效（如低速/换向）的通道不能喂真值，退回使用预测值
                fb = torch.where(valid[:, t, :].bool(), fb, y_hat_clamped.detach())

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
        # 单层 GRU(10->32) + 线性读出头(32->3)，参数约 4.3k，ONNX 文件约 18 KB
        self.gru = nn.GRU(input_size=in_dim, hidden_size=hidden_dim, num_layers=1, batch_first=True)
        self.head = nn.Linear(hidden_dim, y_dim)

    def forward(self, x_seq: torch.Tensor, h0: torch.Tensor = None) -> Tuple[torch.Tensor, torch.Tensor]:
        """Sequence or single-step forward: x_seq [B, T, 10], h0 [1, B, H] -> (y [B, T, 3], h_n [1, B, H])."""
        # h0=None 时 PyTorch 自动用全 0 隐状态；训练时每个 128 帧窗口都从 0 状态开始
        out, h_n = self.gru(x_seq, h0)
        y = self.head(out)  # 对每个时间步都输出一次预测（seq-to-seq）
        return y, h_n


class IMUGRUStepWrapper(nn.Module):
    """ONNX-friendly single-step streaming wrapper for RK3588 50 Hz inference.

    把隐状态显式作为输入/输出：部署端每 20 ms 喂一帧 x_step 和上一步的 h_prev，
    拿回预测和 h_next 自己保存。这样每帧计算量 O(1)，不需要缓存历史序列。
    """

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
    # 权重 w = 1 + alpha*|真值|：滑移越大的帧权重越大（alpha=3 时 s=0.5 的帧权重 2.5）
    # beta 通道再乘 beta_weight：因为 beta 数值通常很小(±0.3 rad)，放大以平衡各通道
    err2 = (y_pred - y_true) ** 2
    w_sr = 1.0 + alpha * torch.abs(y_true[..., 0])
    w_sl = 1.0 + alpha * torch.abs(y_true[..., 1])
    w_bt = beta_weight * (1.0 + alpha * torch.abs(y_true[..., 2]))

    weighted = torch.stack((w_sr, w_sl, w_bt), dim=-1) * err2
    m = mask.to(y_pred.dtype)
    if m.ndim == weighted.ndim - 1:
        m = m.unsqueeze(-1).expand_as(weighted)
    # mask 为每个通道独立的有效性（valid_r/valid_l/valid_beta），只对有效标签求平均
    return (weighted * m).sum() / torch.clamp(m.sum(), min=1.0)
