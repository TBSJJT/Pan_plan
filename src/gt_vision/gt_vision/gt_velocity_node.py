#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gt_velocity_node: PC-side overhead AprilTag ground-truth pose & velocity publisher.

Reads TF transform (camera_frame -> tag_frame) produced by apriltag_ros,
projects onto ground plane, applies irregular-dt Savitzky-Golay smoothing &
differentiation, and publishes:
  - /gt/pose  (geometry_msgs/PoseStamped)
  - /gt/twist (geometry_msgs/TwistStamped, body-frame true vx, vy, wz)
  - /gt/odom  (nav_msgs/Odometry, world pose + body twist for RViz comparison)
Service:
  - /gt/reset_origin (std_srvs/Trigger) to re-zero world origin at current robot pose.
"""

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from gt_vision.smoother import (
    SavitzkyGolayPoseDifferentiator,
    rot_matrix_to_planar_xy_yaw,
)


def _yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class GtVelocityNode(Node):
    """Publishes smooth overhead-camera ground truth pose and body velocity."""

    def __init__(self) -> None:
        super().__init__("gt_velocity_node")

        self.camera_frame = str(
            self.declare_parameter("camera_frame", "overhead_camera_optical_frame").value
        )
        self.tag_frame = str(self.declare_parameter("tag_frame", "robot_tag_0").value)
        self.gt_world_frame = str(self.declare_parameter("gt_world_frame", "gt_world").value)
        self.gt_base_frame = str(self.declare_parameter("gt_base_frame", "gt_base_link").value)
        self.poll_rate_hz = float(self.declare_parameter("poll_rate_hz", 30.0).value)
        self.max_tf_age_sec = float(self.declare_parameter("max_tf_age_sec", 0.15).value)
        self.sg_window_size = int(self.declare_parameter("sg_window_size", 9).value)
        self.sg_poly_order = int(self.declare_parameter("sg_poly_order", 2).value)
        self.tag_yaw_offset_rad = float(self.declare_parameter("tag_yaw_offset_rad", 0.0).value)
        self.tag_x = float(self.declare_parameter("tag_x_m", 0.0).value)
        self.tag_y = float(self.declare_parameter("tag_y_m", 0.0).value)
        # Metadata only. The tag pose already includes its optical depth.
        self.tag_height = float(self.declare_parameter("tag_height_m", 0.0).value)
        if self.tag_height < 0.0 or not all(map(math.isfinite, (
                self.tag_x, self.tag_y, self.tag_height, self.tag_yaw_offset_rad))):
            raise ValueError("Invalid tag mount or negative height above ground")
        self.auto_zero = bool(self.declare_parameter("auto_zero_on_first_pose", True).value)
        self.publish_gt_tf = bool(self.declare_parameter("publish_gt_tf", False).value)

        self.smoother = SavitzkyGolayPoseDifferentiator(
            window_size=self.sg_window_size,
            vel_ema_alpha=float(self.declare_parameter("vel_ema_alpha", 0.55).value),
            max_gap_sec=0.15,
            poly_order=self.sg_poly_order,
            auto_zero_origin=self.auto_zero,
        )

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.pub_pose = self.create_publisher(PoseStamped, "/gt/pose", 20)
        self.pub_twist = self.create_publisher(TwistStamped, "/gt/twist", 20)
        self.pub_odom = self.create_publisher(Odometry, "/gt/odom", 20)
        self.create_service(Trigger, "/gt/reset_origin", self._on_reset_origin)

        self._last_tf_stamp_ns: Optional[int] = None
        self._sample_count = 0

        self.create_timer(1.0 / max(5.0, self.poll_rate_hz), self._poll_tf)
        self.create_timer(2.0, self._log_status)
        self.get_logger().info(
            f"gt_velocity_node started: {self.camera_frame} -> {self.tag_frame}, "
            f"tag xy=({self.tag_x:.3f}, {self.tag_y:.3f}) m, "
            f"height={self.tag_height:.3f} m, yaw offset={self.tag_yaw_offset_rad:.3f} rad, "
            f"SG(W={self.sg_window_size}, p={self.sg_poly_order})"
        )

    def _on_reset_origin(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self.smoother.reset_origin()
        resp.success = True
        resp.message = "Ground-truth world origin reset; next AprilTag detection will set (0, 0, 0)."
        self.get_logger().info(resp.message)
        return resp

    def _poll_tf(self) -> None:
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.camera_frame, self.tag_frame, Time()
            )
        except TransformException:
            return

        stamp = tf_msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns == 0 or (self._last_tf_stamp_ns is not None and stamp_ns <= self._last_tf_stamp_ns):
            return

        now_ns = self.get_clock().now().nanoseconds
        age_sec = (now_ns - stamp_ns) * 1e-9
        if not 0 <= age_sec <= self.max_tf_age_sec:
            return

        self._last_tf_stamp_ns = stamp_ns
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        x_raw, y_raw, yaw_raw = rot_matrix_to_planar_xy_yaw(
            (t.x, t.y, t.z), (q.x, q.y, q.z, q.w), self.tag_yaw_offset_rad, self.tag_x, self.tag_y
        )

        if not all(map(math.isfinite, (x_raw, y_raw, yaw_raw))) or t.z <= 0:
            return
        sample = self.smoother.update(stamp_ns * 1e-9, x_raw, y_raw, yaw_raw)
        self._sample_count += 1
        qx, qy, qz, qw = _yaw_to_quat(sample.yaw)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.gt_world_frame
        pose_msg.pose.position.x = sample.x
        pose_msg.pose.position.y = sample.y
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pub_pose.publish(pose_msg)

        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = self.gt_base_frame
        twist_msg.twist.linear.x = sample.vx_body
        twist_msg.twist.linear.y = sample.vy_body
        twist_msg.twist.angular.z = sample.wz
        self.pub_twist.publish(twist_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.gt_world_frame
        odom_msg.child_frame_id = self.gt_base_frame
        odom_msg.pose.pose = pose_msg.pose
        odom_msg.twist.twist = twist_msg.twist
        self.pub_odom.publish(odom_msg)

        if self.publish_gt_tf:
            out_tf = TransformStamped()
            out_tf.header.stamp = stamp
            out_tf.header.frame_id = self.gt_world_frame
            out_tf.child_frame_id = self.gt_base_frame
            out_tf.transform.translation.x = sample.x
            out_tf.transform.translation.y = sample.y
            out_tf.transform.rotation = pose_msg.pose.orientation
            self.tf_broadcaster.sendTransform(out_tf)

    def _log_status(self) -> None:
        self.get_logger().info(f"gt_velocity_node published {self._sample_count} samples")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GtVelocityNode()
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
