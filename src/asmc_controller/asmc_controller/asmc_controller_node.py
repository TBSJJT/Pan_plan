#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
50 Hz RK3588 ROS2 Anti-Slip Trajectory Tracking Controller Node (Backstepping + Velocity ASMC).

Supports:
  - path_source = 'circle' | 'figure8' : indoor/outdoor thesis benchmark paths
  - path_source = 'nav2_plan'          : tracks Nav2 global /plan paths on laser-SLAM maps
  - enable_slip_compensation = true|false : one-flag A/B ablation switch
"""

import math
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from delivery_base.freshness import Freshness
from std_msgs.msg import Float64MultiArray

from asmc_controller.controller import (
    ReferencePoint,
    VelocityASMCController,
    eval_analytic_path,
    track_nav2_path,
)


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class AsmcControllerNode(Node):
    """50 Hz trajectory tracker outputting compensated wheel speeds to STM32."""

    def __init__(self) -> None:
        super().__init__("asmc_controller_node")

        self.path_source = str(self.declare_parameter("path_source", "circle").value).lower()
        self.path_scale_m = float(self.declare_parameter("path_scale_m", 0.65).value)
        self.path_period_s = float(self.declare_parameter("path_period_s", 35.0).value)
        self.nav2_cruise_speed = float(self.declare_parameter("nav2_cruise_speed_mps", 0.25).value)
        self.nav2_lookahead = float(self.declare_parameter("nav2_lookahead_m", 0.22).value)
        self.nav2_goal_tol = float(self.declare_parameter("nav2_goal_tolerance_m", 0.08).value)

        self.enable_slip_comp = bool(self.declare_parameter("enable_slip_compensation", False).value)
        self.require_slip = bool(self.declare_parameter("require_slip", False).value) or self.enable_slip_comp
        self.feedback_timeout = float(self.declare_parameter("feedback_timeout_s", 0.12).value)
        self._armed = False
        self.freshness = Freshness(self)
        self.slip_timeout_s = float(self.declare_parameter("slip_timeout_s", 0.12).value)

        self.wheel_radius_m = float(self.declare_parameter("wheel_radius_m", 0.04918).value)
        track_width_m = float(self.declare_parameter("track_width_m", 0.250).value)
        skid_chi = float(self.declare_parameter("skid_steer_chi", 1.612).value)
        self.eff_half_track = 0.5 * track_width_m * skid_chi

        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        v_max = float(self.declare_parameter("max_wheel_speed_mps", 0.70).value)
        self.output_mode = str(self.declare_parameter("output_mode", "wheel").value).lower()

        if self.path_source not in ("circle", "figure8", "nav2_plan") or self.output_mode not in ("wheel", "twist"):
            raise ValueError("Invalid path source or control mode")
        if not all(math.isfinite(x) and x > 0 for x in (v_max, self.rate_hz, track_width_m, skid_chi,
                self.wheel_radius_m, self.feedback_timeout, self.slip_timeout_s, self.path_period_s)):
            raise ValueError("Invalid speed, timing or chassis geometry")
        self.ctrl = VelocityASMCController(
            half_track_m=0.5 * track_width_m,
            skid_chi=skid_chi,
            v_max=v_max,
            k1=float(self.declare_parameter("k1", 2.2).value),
            k2=float(self.declare_parameter("k2", 8.5).value),
            k3=float(self.declare_parameter("k3", 3.0).value),
            psi=float(self.declare_parameter("psi", 4.0).value),
            eps=float(self.declare_parameter("eps", 0.08).value),
            rho1=float(self.declare_parameter("rho1", 0.45).value),
            rho2=float(self.declare_parameter("rho2", 0.50).value),
        )

        odom_topic = str(self.declare_parameter("odom_topic", "/odom").value)
        wheel_topic = str(self.declare_parameter("wheel_states_topic", "/wheel_states").value)
        slip_topic = str(self.declare_parameter("slip_est_topic", "/slip_est").value)
        plan_topic = str(self.declare_parameter("plan_topic", "/plan").value)

        self._odom_pose: Optional[Tuple[float, float, float]] = None
        self._wheel_lr: Tuple[float, float] = (0.0, 0.0)
        self._slip_est: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_tick = None
        if self.path_source == "nav2_plan":
            self._tf = Buffer()
            self._listener = TransformListener(self._tf, self)
        self._nav2_waypoints: List[Tuple[float, float]] = []
        self._start_time: Optional[float] = None
        self._origin_offset: Optional[Tuple[float, float, float]] = None
        self._step_count = 0

        self.pub_wheels = self.create_publisher(Float64MultiArray, "/cmd_wheel_speeds", 10)
        self.pub_twist = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_ref_pose = self.create_publisher(PoseStamped, "/asmc/reference_pose", 10)
        self.pub_err = self.create_publisher(Vector3Stamped, "/asmc/tracking_error", 10)
        self.pub_ref_path = self.create_publisher(NavPath, "/asmc/reference_path", 1)

        self.create_service(SetBool, "/asmc/enable", self._enable)
        self.create_subscription(Imu, self.declare_parameter("imu_topic", "/imu/data_raw").value, self._on_imu, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.create_subscription(JointState, wheel_topic, self._on_wheels, 20)
        self.create_subscription(Vector3Stamped, slip_topic, self._on_slip, 20)
        self.create_subscription(NavPath, plan_topic, self._on_plan, 5)

        self.create_timer(1.0 / max(10.0, self.rate_hz), self._control_loop)
        self.create_timer(1.0, self._publish_preview_path)

        self.get_logger().info(
            f"asmc_controller_node started: path={self.path_source}, slip_comp={self.enable_slip_comp}, "
            f"output={self.output_mode}, 2b_eff={2*self.eff_half_track:.3f}m @ {self.rate_hz:.0f} Hz"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not self.freshness.accept("odom", msg, self.feedback_timeout, (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        if not 0.95 < q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1.05:
            self.freshness.last.pop("odom", None)
            return
        yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self._odom_pose = (float(p.x), float(p.y), yaw)
        if self._origin_offset is None:
            self._origin_offset = self._odom_pose

    def _on_wheels(self, msg: JointState) -> None:
        if len(msg.velocity) < 4:
            self.freshness.last.pop("wheel", None)
            return
        if self.freshness.accept("wheel", msg, self.feedback_timeout, msg.velocity[:4]):
            r = self.wheel_radius_m
            vl = 0.5 * (float(msg.velocity[0]) + float(msg.velocity[2])) * r
            vr = 0.5 * (float(msg.velocity[1]) + float(msg.velocity[3])) * r
            self._wheel_lr = (vl, vr)

    def _on_slip(self, msg: Vector3Stamped) -> None:
        values = (msg.vector.x, msg.vector.y, msg.vector.z)
        if self.freshness.accept("slip", msg, self.slip_timeout_s, values):
            self._slip_est = values

    def _on_imu(self, msg):
        self.freshness.accept("imu", msg, self.feedback_timeout,
                              (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.angular_velocity.z))

    def _missing(self):
        for name in ("odom", "wheel", "imu"):
            if not self.freshness.fresh(name, self.feedback_timeout):
                return name
        if self.require_slip and not self.freshness.fresh("slip", self.slip_timeout_s):
            return "slip"
        if self.path_source == "nav2_plan" and (len(self._nav2_waypoints) < 2 or
                not self.freshness.fresh("plan", 2.0)):
            return "plan"
        return None

    def _stop(self, reason):
        if self._armed:
            self.get_logger().warn(f"ASMC disarmed: {reason}")
        self._armed = False
        self.ctrl.reset()
        self._start_time = self._last_tick = None
        self._send_command(0.0, 0.0)

    def _enable(self, request, response):
        missing = self._missing()
        if not request.data or missing:
            self._stop(missing or "operator")
            response.success = not request.data
            response.message = f"Missing or stale: {missing}" if request.data else "Stopped"
        else:
            if not self._armed:
                self._origin_offset = self._odom_pose
                self.ctrl.reset()
                self._armed = True
                self._last_tick = time.monotonic()
            response.success, response.message = True, "Armed"
        return response

    def _reference(self, t):
        ref = eval_analytic_path(self.path_source, t, self.path_scale_m, self.path_period_s)
        x, y, yaw = self._origin_offset or (0.0, 0.0, 0.0)
        yaw -= eval_analytic_path(self.path_source, 0.0, self.path_scale_m, self.path_period_s).yaw
        c, s = math.cos(yaw), math.sin(yaw)
        return ReferencePoint(x + c*ref.x - s*ref.y, y + s*ref.x + c*ref.y,
                              yaw + ref.yaw, ref.vr, ref.wr)

    def _on_plan(self, msg: NavPath) -> None:
        if self.path_source != "nav2_plan":
            return
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if msg.header.frame_id != "odom":
            try:
                tf = self._tf.lookup_transform("odom", msg.header.frame_id, Time()).transform
            except TransformException:
                self._nav2_waypoints = []
                return
            q = tf.rotation
            yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
            c, s = math.cos(yaw), math.sin(yaw)
            pts = [(tf.translation.x + c*x - s*y, tf.translation.y + s*x + c*y) for x, y in pts]
        if self.freshness.accept("plan", msg, 2.0, (x for pt in pts for x in pt)):
            self._nav2_waypoints = pts
        self.get_logger().info(f"Received Nav2 /plan with {len(self._nav2_waypoints)} waypoints")

    def _publish_preview_path(self) -> None:
        if self.path_source not in ("circle", "figure8"):
            return
        path_msg = NavPath()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "odom"
        for k in range(120):
            tk = (k / 119.0) * self.path_period_s
            rp = self._reference(tk)
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = rp.x
            ps.pose.position.y = rp.y
            qx, qy, qz, qw = _yaw_to_quat(rp.yaw)
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = qx, qy, qz, qw
            path_msg.poses.append(ps)
        self.pub_ref_path.publish(path_msg)

    def _control_loop(self) -> None:
        if not self._armed:
            self._send_command(0.0, 0.0)
            return
        now = time.monotonic()
        reason = self._missing()
        if reason or now - self._last_tick > self.feedback_timeout:
            self._stop(reason or "control deadline")
            return
        self._last_tick = now
        if self._start_time is None:
            self._start_time = now

        x_cur, y_cur, yaw_cur = self._odom_pose
        dt = 1.0 / max(10.0, self.rate_hz)

        if self.path_source in ("circle", "figure8"):
            t_el = now - self._start_time
            if t_el > self.path_period_s:
                # Completed full loop -> hold zero cleanly
                self._stop("trajectory finished or unavailable")
                return
            ref = self._reference(t_el)
        else:
            ref = track_nav2_path(
                self._nav2_waypoints,
                x_cur,
                y_cur,
                cruise_speed=self.nav2_cruise_speed,
                lookahead_m=self.nav2_lookahead,
                goal_tol_m=self.nav2_goal_tol,
            )
            if ref is None:
                self._stop("trajectory finished or unavailable")
                return

        slip_valid = self.enable_slip_comp
        sr_hat, sl_hat, beta_hat = self._slip_est if slip_valid else (0.0, 0.0, 0.0)

        vL_cmd, vR_cmd, (e1, e2, ep) = self.ctrl.compute(
            x_cur,
            y_cur,
            yaw_cur,
            ref,
            self._wheel_lr[0],
            self._wheel_lr[1],
            dt,
            enable_slip_comp=slip_valid,
            sr_hat=sr_hat,
            sl_hat=sl_hat,
            beta_hat=beta_hat,
        )
        if not all(map(math.isfinite, (vL_cmd, vR_cmd, e1, e2, ep))):
            self._stop("invalid output")
            return
        self._send_command(vL_cmd, vR_cmd)
        self._step_count += 1

        stamp = self.get_clock().now().to_msg()
        rp_msg = PoseStamped()
        rp_msg.header.stamp = stamp
        rp_msg.header.frame_id = "odom"
        rp_msg.pose.position.x = ref.x
        rp_msg.pose.position.y = ref.y
        qx, qy, qz, qw = _yaw_to_quat(ref.yaw)
        rp_msg.pose.orientation.x, rp_msg.pose.orientation.y, rp_msg.pose.orientation.z, rp_msg.pose.orientation.w = qx, qy, qz, qw
        self.pub_ref_pose.publish(rp_msg)

        err_msg = Vector3Stamped()
        err_msg.header.stamp = stamp
        err_msg.header.frame_id = "base_footprint"
        err_msg.vector.x = e1
        err_msg.vector.y = e2
        err_msg.vector.z = ep
        self.pub_err.publish(err_msg)

    def _send_command(self, vL: float, vR: float) -> None:
        if self.output_mode == "wheel":
            msg = Float64MultiArray()
            msg.data = [float(vL), float(vR)]
            self.pub_wheels.publish(msg)
        else:
            tw = Twist()
            tw.linear.x = 0.5 * (vR + vL)
            tw.angular.z = (vR - vL) / (2.0 * self.eff_half_track)
            self.pub_twist.publish(tw)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AsmcControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._send_command(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
