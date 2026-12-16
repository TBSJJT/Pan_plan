#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS-independent Backstepping + Velocity-Level ASMC Controller & Reference Path Generator.
Direction-aware slip compensation with bounded inverse gain.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np
from delivery_base.slip import MIN_SPEED, bounded_gain, wheel_command


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class ReferencePoint:
    x: float
    y: float
    yaw: float
    vr: float
    wr: float


def eval_analytic_path(
    path_type: str, t_sec: float, scale: float = 0.65, period_s: float = 35.0
) -> ReferencePoint:
    """Analytical Circle or Figure-8 reference trajectory anchored so t=0 starts at (0, 0) heading +X/+Y."""
    w = 2.0 * math.pi / max(1.0, period_s)
    pt = path_type.lower()
    if pt == "circle":
        # Shift circle center to (0, -scale) so robot starts at (0, 0) heading +X (yaw = 0)!
        x = scale * math.sin(w * t_sec)
        y = scale * (math.cos(w * t_sec) - 1.0)
        dx = scale * w * math.cos(w * t_sec)
        dy = -scale * w * math.sin(w * t_sec)
        ddx = -scale * (w**2) * math.sin(w * t_sec)
        ddy = -scale * (w**2) * math.cos(w * t_sec)
    elif pt == "figure8":
        # Starts at (0, 0) heading atan2(1, 2)
        x = scale * math.sin(2.0 * w * t_sec)
        y = scale * math.sin(w * t_sec)
        dx = 2.0 * scale * w * math.cos(2.0 * w * t_sec)
        dy = scale * w * math.cos(w * t_sec)
        ddx = -4.0 * scale * (w**2) * math.sin(2.0 * w * t_sec)
        ddy = -scale * (w**2) * math.sin(w * t_sec)
    else:
        raise ValueError(f"Unsupported analytic path_type: {path_type}")

    v_sq = dx * dx + dy * dy
    vr = math.sqrt(v_sq)
    yaw = math.atan2(dy, dx)
    wr = (dx * ddy - dy * ddx) / max(1e-9, v_sq)
    return ReferencePoint(x=x, y=y, yaw=yaw, vr=vr, wr=wr)


def track_nav2_path(
    waypoints: List[Tuple[float, float]],
    x_cur: float,
    y_cur: float,
    cruise_speed: float = 0.25,
    lookahead_m: float = 0.22,
    goal_tol_m: float = 0.08,
) -> Optional[ReferencePoint]:
    """Select lookahead target & curvature-derived reference (vr, wr) along a Nav2 /plan polyline."""
    if len(waypoints) < 2:
        return None
    pts = np.asarray(waypoints, dtype=float)
    dists = np.hypot(pts[:, 0] - x_cur, pts[:, 1] - y_cur)
    dist_to_goal = float(dists[-1])
    if dist_to_goal <= goal_tol_m:
        yaw_end = math.atan2(pts[-1, 1] - pts[-2, 1], pts[-1, 0] - pts[-2, 0])
        return ReferencePoint(float(pts[-1, 0]), float(pts[-1, 1]), yaw_end, 0.0, 0.0)

    closest = int(np.argmin(dists))
    target_idx = closest
    accum = 0.0
    while target_idx + 1 < len(pts) and accum < lookahead_m:
        accum += float(np.hypot(pts[target_idx + 1, 0] - pts[target_idx, 0], pts[target_idx + 1, 1] - pts[target_idx, 1]))
        target_idx += 1

    p_prev = pts[max(0, target_idx - 1)]
    p_curr = pts[target_idx]
    p_next = pts[min(len(pts) - 1, target_idx + 1)]
    yaw_ref = math.atan2(p_curr[1] - p_prev[1], p_curr[0] - p_prev[0])

    # Slow down gently when approaching the final goal
    vr = cruise_speed * min(1.0, dist_to_goal / max(lookahead_m, 0.15))

    # Discrete curvature estimate for feedforward angular rate wr = vr * kappa
    if target_idx + 1 < len(pts):
        yaw_next = math.atan2(p_next[1] - p_curr[1], p_next[0] - p_curr[0])
        ds = max(0.02, float(np.hypot(p_next[0] - p_curr[0], p_next[1] - p_curr[1])))
        kappa = wrap_to_pi(yaw_next - yaw_ref) / ds
    else:
        kappa = 0.0
    wr = max(-1.5, min(1.5, vr * kappa))
    return ReferencePoint(float(p_curr[0]), float(p_curr[1]), yaw_ref, vr, wr)


@dataclass
class VelocityASMCController:
    """50 Hz Backstepping + Velocity-Level PI-Sliding-Surface ASMC Controller."""

    half_track_m: float = 0.133
    v_max: float = 0.70
    k1: float = 2.2
    k2: float = 8.5
    k3: float = 3.0
    psi: float = 4.0
    eps: float = 0.08
    rho1: float = 0.45
    rho2: float = 0.50
    skid_chi: float = 1.0

    def __post_init__(self) -> None:
        self.ec_int = np.zeros(2, dtype=float)
        self.lam_ad = np.array([0.05, 0.05], dtype=float)

    def reset(self) -> None:
        self.ec_int[:] = 0.0
        self.lam_ad[:] = 0.05

    def compute(
        self,
        x_cur: float,
        y_cur: float,
        yaw_cur: float,
        ref: ReferencePoint,
        vL_meas: float,
        vR_meas: float,
        dt: float,
        enable_slip_comp: bool = False,
        sr_hat: float = 0.0,
        sl_hat: float = 0.0,
        beta_hat: float = 0.0,
    ) -> Tuple[float, float, Tuple[float, float, float]]:
        """Return (vL_cmd, vR_cmd, (e1, e2, ep))."""
        dx = ref.x - x_cur
        dy = ref.y - y_cur
        ct, st = math.cos(yaw_cur), math.sin(yaw_cur)
        e1 = dx * ct + dy * st
        e2 = -dx * st + dy * ct
        e3 = wrap_to_pi(ref.yaw - yaw_cur)
        ep = math.hypot(dx, dy)

        if ref.vr <= 1e-4 and abs(ref.wr) <= 1e-4 and ep < 0.05:
            self.ec_int *= 0.8
            return 0.0, 0.0, (e1, e2, ep)

        # Label ground speeds already include scrub. Use physical track for
        # compensated kinematics, effective track only for raw wheel speeds.
        b = self.half_track_m * (1.0 if enable_slip_comp else self.skid_chi)
        gr = bounded_gain(vR_meas, sr_hat) if enable_slip_comp else 1.0
        gl = bounded_gain(vL_meas, sl_hat) if enable_slip_comp else 1.0
        vR_est, vL_est = vR_meas * gr, vL_meas * gl
        v_est = 0.5 * (vR_est + vL_est)
        w_est = (vR_est - vL_est) / (2.0 * b)
        beta_c = max(-0.35, min(0.35, beta_hat)) if enable_slip_comp and abs(v_est) >= MIN_SPEED else 0.0
        e3_ctrl = wrap_to_pi(e3 - beta_c)

        v_des = ref.vr * math.cos(e3_ctrl) + self.k1 * e1
        w_des = ref.wr + self.k2 * max(0.08, ref.vr) * e2 + self.k3 * max(0.08, ref.vr) * math.sin(e3_ctrl)

        ec = np.array([v_des - v_est, w_des - w_est], dtype=float)
        self.ec_int = np.clip(self.ec_int + dt * ec, -0.6, 0.6)
        ss = ec + self.psi * self.ec_int
        sat_s = np.clip(ss / self.eps, -1.0, 1.0)

        self.lam_ad = np.clip(
            self.lam_ad + dt * (self.rho1 * (ss * sat_s) / (self.rho2 + ss**2) - 0.05 * (self.lam_ad - 0.05)),
            0.02,
            0.40,
        )

        v_ctrl = v_des + self.lam_ad[0] * sat_s[0] + 0.35 * ec[0]
        w_ctrl = w_des + self.lam_ad[1] * sat_s[1] + 0.35 * ec[1]

        u_vL = wheel_command(v_ctrl - b * w_ctrl, vL_meas, gl)
        u_vR = wheel_command(v_ctrl + b * w_ctrl, vR_meas, gr)

        return (
            float(max(-self.v_max, min(self.v_max, u_vL))),
            float(max(-self.v_max, min(self.v_max, u_vR))),
            (e1, e2, ep),
        )
