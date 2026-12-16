#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
50 Hz RK3588 ROS2 node for online slip parameter estimation (ONNX Runtime CPU FP32).

Subscribes:
  - /wheel_states (sensor_msgs/JointState)
  - /imu/data_raw (sensor_msgs/Imu)
Publishes:
  - /slip_est            (geometry_msgs/Vector3Stamped: x=s_r, y=s_l, z=beta_rad)
  - /slip_est/latency_ms (std_msgs/Float32: single-frame ONNX inference latency)
"""

import os
from delivery_base.freshness import Freshness
from typing import Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3Stamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32

from slip_estimator.inference import OnnxSlipEngine


class SlipEstimatorNode(Node):
    """50 Hz online slip estimator running FP32 ONNX Runtime on CPU."""

    def __init__(self) -> None:
        super().__init__("slip_estimator_node")

        pkg_share = get_package_share_directory("slip_estimator")
        model_type = str(self.declare_parameter("model_type", "gru").value).lower()
        default_onnx = os.path.join(
            pkg_share, "models", "gru_imu_slip.onnx" if model_type == "gru" else "narx_baseline.onnx"
        )
        default_scaler = os.path.join(pkg_share, "models", "scaler.json")

        model_path = str(self.declare_parameter("model_path", "").value).strip() or default_onnx
        scaler_path = str(self.declare_parameter("scaler_path", "").value).strip() or default_scaler

        self.wheel_radius_m = float(self.declare_parameter("wheel_radius_m", 0.04918).value)
        track_width_m = float(self.declare_parameter("track_width_m", 0.250).value)
        skid_chi = float(self.declare_parameter("skid_steer_chi", 1.612).value)
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        min_speed = float(self.declare_parameter("min_moving_speed_mps", 0.04).value)
        ema_alpha = float(self.declare_parameter("output_ema_alpha", 0.75).value)

        wheel_topic = str(self.declare_parameter("wheel_states_topic", "/wheel_states").value)
        imu_topic = str(self.declare_parameter("imu_topic", "/imu/data_raw").value)
        slip_topic = str(self.declare_parameter("slip_est_topic", "/slip_est").value)
        latency_topic = str(self.declare_parameter("latency_topic", "/slip_est/latency_ms").value)

        self.freshness = Freshness(self)
        self.timeout = float(self.declare_parameter("input_timeout_s", 0.10).value)
        self._sample_ns = None
        self.engine = OnnxSlipEngine(
            require_real=True, wheel_radius_m=self.wheel_radius_m,
            model_type=model_type,
            model_path=model_path,
            scaler_path=scaler_path,
            track_width_m=track_width_m,
            skid_steer_chi=skid_chi,
            dt=1.0 / max(10.0, self.rate_hz),
            min_moving_speed_mps=min_speed,
            output_ema_alpha=ema_alpha,
        )

        self._latest_wheels: Optional[Tuple[float, float, float, float]] = None
        self._latest_imu: Optional[Tuple[float, float, float]] = None
        self._frame_count = 0
        self._lat_sum_ms = 0.0
        self._lat_max_ms = 0.0

        self.pub_slip = self.create_publisher(Vector3Stamped, slip_topic, 20)
        self.pub_lat = self.create_publisher(Float32, latency_topic, 20)

        self.create_subscription(JointState, wheel_topic, self._on_wheels, 20)
        self.create_subscription(Imu, imu_topic, self._on_imu, 20)
        self.create_timer(1.0 / max(10.0, self.rate_hz), self._infer_loop)
        self.create_timer(2.0, self._status_loop)

        self.get_logger().info(
            f"slip_estimator_node ready: type={model_type}, model={os.path.basename(model_path)}, "
            f"R={self.wheel_radius_m:.3f}m, 2b={track_width_m:.3f}m @ {self.rate_hz:.0f} Hz"
        )

    def _on_wheels(self, msg: JointState) -> None:
        if len(msg.velocity) < 4:
            self.freshness.last.pop("wheel", None)
            return
        if self.freshness.accept("wheel", msg, self.timeout, msg.velocity[:4]):
            r = self.wheel_radius_m
            self._latest_wheels = (
                float(msg.velocity[0]) * r,
                float(msg.velocity[1]) * r,
                float(msg.velocity[2]) * r,
                float(msg.velocity[3]) * r,
            )

    def _on_imu(self, msg: Imu) -> None:
        values = (
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.angular_velocity.z),
        )

        if self.freshness.accept("imu", msg, self.timeout, values):
            self._latest_imu = values

    def _infer_loop(self) -> None:
        if not all(self.freshness.fresh(k, self.timeout) for k in ("wheel", "imu")):
            if self._sample_ns is not None:
                self.engine.reset()
                self._sample_ns = None
            return
        w, i = (self.freshness.last[k][0] for k in ("wheel", "imu"))
        stamp = min(w, i)
        if abs(w - i) > 15_000_000 or (self._sample_ns is not None and stamp <= self._sample_ns):
            return
        dt = None if self._sample_ns is None else (stamp - self._sample_ns) * 1e-9
        self._sample_ns = stamp
        res = self.engine.step(*self._latest_wheels, *self._latest_imu, dt_override=dt)

        msg = Vector3Stamped()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.header.frame_id = "base_footprint"
        msg.vector.x = res.s_r
        msg.vector.y = res.s_l
        msg.vector.z = res.beta_rad
        self.pub_slip.publish(msg)

        lat = Float32()
        lat.data = float(res.latency_ms)
        self.pub_lat.publish(lat)

        self._frame_count += 1
        self._lat_sum_ms += res.latency_ms
        if res.latency_ms > self._lat_max_ms:
            self._lat_max_ms = res.latency_ms

    def _status_loop(self) -> None:
        if self._frame_count == 0:
            return
        avg_ms = self._lat_sum_ms / self._frame_count
        self.get_logger().info(
            f"slip_est frames={self._frame_count}, latency avg={avg_ms:.3f}ms max={self._lat_max_ms:.3f}ms"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlipEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
