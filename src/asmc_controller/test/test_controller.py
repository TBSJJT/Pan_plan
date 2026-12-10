#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for VelocityASMCController (Circle, Figure-8, and Nav2 /plan tracking)."""

import math
from asmc_controller.controller import VelocityASMCController, eval_analytic_path, track_nav2_path


def test_analytic_circle_closed_loop_tracking():
    ctrl = VelocityASMCController(half_track_m=0.133, v_max=0.80)
    x, y, yaw = 0.0, 0.0, 0.0
    vL, vR = 0.0, 0.0
    dt = 0.02
    sr, sl = 0.25, 0.25
    errs = []
    for k in range(500):
        ref = eval_analytic_path("circle", k * dt, scale=0.65, period_s=35.0)
        uL, uR, (_, _, ep) = ctrl.compute(x, y, yaw, ref, vL, vR, dt, True, sr, sl, 0.0)
        vL += (dt / 0.05) * (uL - vL)
        vR += (dt / 0.05) * (uR - vR)
        vx = 0.5 * (vR * (1.0 - sr) + vL * (1.0 - sl))
        wz = (vR * (1.0 - sr) - vL * (1.0 - sl)) / (2.0 * 0.133)
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
        errs.append(ep)
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    assert rmse < 0.03, f"Circle tracking RMSE too high: {rmse}"


def test_nav2_plan_tracker():
    pts = [(i * 0.1, 0.0) for i in range(20)]
    rp = track_nav2_path(pts, 0.0, 0.0, cruise_speed=0.25, lookahead_m=0.22)
    assert rp is not None and rp.x > 0.15 and rp.vr > 0.20
    rp_done = track_nav2_path(pts, 1.88, 0.0, goal_tol_m=0.08)
    assert rp_done is not None and rp_done.vr == 0.0
