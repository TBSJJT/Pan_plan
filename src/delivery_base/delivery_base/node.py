#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32BridgeNode：基于协议 v2 的 100 Hz 四驱橡胶轮底盘 ROS2 桥接节点。

同时服务两套上层链路（零冲突无缝切换）：
1. 原有建图与导航链路（SLAM Toolbox + Nav2 + lslidar + delivery_description）：
   - 订阅 /cmd_vel -> 0x10 Twist 帧
   - 发布 /odom + TF (odom -> base_footprint) + /imu/data_raw
2. 滑移率在线估计与 ASMC 抗滑控制链路：
   - 发布 /wheel_states (JointState @ 100 Hz，四轮累计 rad、rad/s、PI 目标 rad/s)
   - 发布 /imu/data (Imu @ 100 Hz，与 /imu/data_raw 同步) + /odom/raw (无滑移补偿基线)
   - 订阅 /slip_est (Vector3Stamped: s_r, s_l, beta) -> 在线补偿 /odom
   - 订阅 /cmd_wheel_speeds (Float64MultiArray: [v_left, v_right]) -> 0x11 Wheel 帧
"""

from dataclasses import dataclass
import math
import time
from typing import Optional

from builtin_interfaces.msg import Time as RosTimeMsg
from geometry_msgs.msg import TransformStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from serial import SerialException
from std_msgs.msg import Float32, Float64MultiArray
from tf2_ros import TransformBroadcaster

from delivery_base.freshness import Freshness
from delivery_base.imu import ImuConverter
from delivery_base.models import (
    ImuSample,
    OdometrySample,
    RawFeedback,
    SlipEstimate,
    VelocityCommand,
    WheelKinematicsSample,
    WheelSpeedCommand,
)
from delivery_base.odometry import (
    OdometryIntegrator,
    Stm32ClockSync,
    WHEEL_JOINT_NAMES,
    WheelSpeedDifferentiator,
)
from delivery_base.parameters import BridgeConfig
from delivery_base.protocol import (
    CommandLimits,
    FeedbackStreamParser,
    encode_velocity_command,
    encode_wheel_command,
)
from delivery_base.serial_transport import SerialTransport


def _sec_to_ros_time(sec_float: float) -> RosTimeMsg:
    if sec_float < 0.0:
        sec_float = 0.0
    sec = int(sec_float)
    nanosec = int(round((sec_float - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    msg = RosTimeMsg()
    msg.sec = sec
    msg.nanosec = nanosec
    return msg


def _yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


@dataclass
class _BridgeStatistics:
    transmitted: int = 0
    received: int = 0
    serial_errors: int = 0


class STM32BridgeNode(Node):
    """连接 ROS2 话题与 STM32F407 协议 v2 串口的核心编排节点。"""

    def __init__(self) -> None:
        super().__init__("stm32_bridge")

        # 第一层：参数与硬件无关算法组件
        self.config = BridgeConfig.from_node(self)
        self.command_limits = CommandLimits(
            linear_x=self.config.max_linear_x,
            angular_z=self.config.max_angular_z,
        )
        self.transport = SerialTransport(
            port=self.config.port,
            baud=self.config.baud,
            startup_delay=self.config.startup_delay,
        )
        self.parser = FeedbackStreamParser()
        self.clock_sync = Stm32ClockSync()
        self.wheel_diff = WheelSpeedDifferentiator(
            encoder_ppr=self.config.encoder_ppr,
            wheel_radius_m=self.config.wheel_radius_m,
            half_track_m=0.5 * self.config.track_width_m,
            skid_chi=self.config.skid_steer_chi,
            window_frames=self.config.vel_diff_window_frames,
        )
        self.imu_converter = ImuConverter(
            acceleration_lsb_per_g=self.config.accel_lsb_per_g,
            gyroscope_lsb_per_dps=self.config.gyro_lsb_per_dps,
            z_sign=self.config.imu_z_sign,
            z_offset_radps=self.config.gyro_z_offset_radps,
            z_deadband=self.config.gyro_z_deadband,
        )
        self.odom_raw = OdometryIntegrator(
            use_imu_angular_velocity=self.config.use_imu_wz_for_twist,
            max_interval=self.config.feedback_timeout,
            track_width_m=self.config.track_width_m,
        )
        self.odom_comp = OdometryIntegrator(
            use_imu_angular_velocity=self.config.use_imu_wz_for_twist,
            max_interval=self.config.feedback_timeout,
            track_width_m=self.config.track_width_m,
        )

        # 第二层：运行状态
        self.freshness = Freshness(self)
        self._cmd_mode = "twist"
        self.target_twist = VelocityCommand(0.0, 0.0)
        self.target_wheels = WheelSpeedCommand(0.0, 0.0)
        self.last_command_time: Optional[float] = None
        self.last_feedback_time: Optional[float] = None
        self.last_reconnect_attempt = 0.0
        self._tx_seq = 0
        self.latest_feedback: Optional[RawFeedback] = None
        self.latest_wheels: Optional[WheelKinematicsSample] = None
        self.latest_imu: Optional[ImuSample] = None
        self.latest_odom: Optional[OdometrySample] = None
        self.latest_slip: Optional[SlipEstimate] = None
        self.stats = _BridgeStatistics()

        # 第三层：ROS2 发布者、订阅者、TF 与定时器
        self.odom_pub = self.create_publisher(Odometry, self.config.odom_topic, 20)
        self.odom_raw_pub = self.create_publisher(Odometry, self.config.odom_raw_topic, 20)
        self.imu_pub = self.create_publisher(Imu, self.config.imu_topic, 20)
        self.imu_compat_pub = (
            self.create_publisher(Imu, self.config.imu_compat_topic, 20)
            if self.config.imu_compat_topic
            and self.config.imu_compat_topic != self.config.imu_topic
            else None
        )
        self.wheel_pub = self.create_publisher(JointState, self.config.wheel_states_topic, 20)
        self.battery_pub = self.create_publisher(Float32, self.config.battery_topic, 5)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, self.config.cmd_vel_topic, self._on_cmd_vel, 10)
        self.create_subscription(
            Float64MultiArray, self.config.cmd_wheel_topic, self._on_cmd_wheels, 10
        )
        self.create_subscription(
            Vector3Stamped, self.config.slip_est_topic, self._on_slip_est, 10
        )

        self.create_timer(1.0 / 400.0, self._receive_loop)
        self.create_timer(1.0 / self.config.tx_rate, self._transmit_loop)
        self.create_timer(self.config.status_period, self._status_loop)

        self._try_connect()

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _try_connect(self) -> None:
        self.last_reconnect_attempt = time.monotonic()
        try:
            self.transport.connect()
            self.last_command_time = self.last_feedback_time = self.latest_slip = None
            self.freshness.last.clear()
            self.parser.reset()
            self.clock_sync.reset()
            self.wheel_diff.reset()
            self.odom_raw.reset_time()
            self.odom_comp.reset_time()
            self.get_logger().info(
                f"串口已连接 (Protocol v2): {self.config.port} @ {self.config.baud} bps "
                f"(R={self.config.wheel_radius_m:.3f}m, 2b={self.config.track_width_m:.3f}m)"
            )
            self._send_stop_burst(self.config.startup_stop_frames)
        except (OSError, SerialException) as exc:
            self.stats.serial_errors += 1
            self.get_logger().warn(f"串口打开失败 ({self.config.port}): {exc}")

    def _send_stop_burst(self, count: int) -> None:
        if not self.transport.is_open or count <= 0:
            return
        for _ in range(count):
            self._tx_seq = (self._tx_seq + 1) & 0xFFFF
            frame = encode_velocity_command(
                VelocityCommand(0.0, 0.0), self.command_limits, seq=self._tx_seq
            )
            self.transport.write(frame)
            self.stats.transmitted += 1

    def _on_cmd_vel(self, msg: Twist) -> None:
        vx, wz = msg.linear.x, msg.angular.z
        if not (math.isfinite(vx) and math.isfinite(wz)):
            self.last_command_time = None
            return
        self._cmd_mode = "twist"
        self.target_twist = VelocityCommand(linear_x=vx, angular_z=wz)
        self.last_command_time = time.monotonic()

    def _on_cmd_wheels(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 2 or not all(map(math.isfinite, msg.data)):
            self.last_command_time = None
            return
        vl, vr = msg.data
        self._cmd_mode = "wheel"
        self.target_wheels = WheelSpeedCommand(v_left=vl, v_right=vr)
        self.last_command_time = time.monotonic()

    def _on_slip_est(self, msg: Vector3Stamped) -> None:
        sr, sl, beta = msg.vector.x, msg.vector.y, msg.vector.z
        if not self.freshness.accept("slip", msg, self.config.slip_timeout, (sr, sl, beta)):
            self.latest_slip = None
            return
        self.latest_slip = SlipEstimate(
            s_r=sr, s_l=sl, beta_rad=beta, stamp_sec=time.monotonic()
        )

    def _transmit_loop(self) -> None:
        now_mono = time.monotonic()
        if not self.transport.is_open:
            if (now_mono - self.last_reconnect_attempt) >= self.config.reconnect_period:
                self._try_connect()
            return

        if self.last_feedback_time is None or now_mono - self.last_feedback_time > self.config.feedback_timeout:
            self.last_command_time = None
        timed_out = (
            self.last_command_time is None
            or (now_mono - self.last_command_time) > self.config.cmd_timeout
        )
        self._tx_seq = (self._tx_seq + 1) & 0xFFFF

        if timed_out:
            frame = encode_velocity_command(
                VelocityCommand(0.0, 0.0), self.command_limits, seq=self._tx_seq
            )
        elif self._cmd_mode == "wheel":
            frame = encode_wheel_command(
                self.target_wheels,
                max_wheel_mps=self.config.max_linear_x,
                seq=self._tx_seq,
            )
        else:
            frame = encode_velocity_command(
                self.target_twist, self.command_limits, seq=self._tx_seq
            )

        try:
            self.transport.write(frame)
            self.stats.transmitted += 1
        except (OSError, SerialException) as exc:
            self.stats.serial_errors += 1
            self.get_logger().error(f"串口发送失败，断开重连: {exc}")
            self.transport.close()

    def _receive_loop(self) -> None:
        if not self.transport.is_open:
            return
        try:
            chunk = self.transport.read_available()
        except (OSError, SerialException) as exc:
            self.stats.serial_errors += 1
            self.get_logger().error(f"串口读取失败，断开重连: {exc}")
            self.transport.close()
            return

        if not chunk:
            return

        arrival_sec = self._now_sec()
        for feedback in self.parser.feed(chunk):
            self._handle_feedback(feedback, arrival_sec)

    def _handle_feedback(self, feedback: RawFeedback, arrival_sec: float) -> None:
        self.stats.received += 1
        self.latest_feedback = feedback
        self.last_feedback_time = time.monotonic()

        stamp_sec, dt_sec = self.clock_sync.map_to_ros_sec(
            feedback.stm32_time_ms, arrival_sec
        )
        ros_stamp = _sec_to_ros_time(stamp_sec)

        wheels = self.wheel_diff.update(feedback)
        imu = self.imu_converter.convert(feedback)
        self.latest_wheels = wheels
        self.latest_imu = imu

        active_slip: Optional[SlipEstimate] = None
        if (
            self.config.use_slip_compensation_in_odom
            and self.latest_slip is not None
            and self.freshness.fresh("slip", self.config.slip_timeout)
        ):
            active_slip = self.latest_slip

        odom_raw = self.odom_raw.update(wheels, imu, dt_sec, slip=None)
        odom_comp = self.odom_comp.update(wheels, imu, dt_sec, slip=active_slip)
        active_odom = odom_comp if self.config.use_slip_compensation_in_odom else odom_raw
        self.latest_odom = active_odom

        self._publish_wheel_states(wheels, ros_stamp)
        self._publish_imu(imu, ros_stamp)
        self.odom_raw_pub.publish(self._build_odom_msg(odom_raw, ros_stamp))
        self.odom_pub.publish(self._build_odom_msg(active_odom, ros_stamp))

        if self.config.publish_odom_tf:
            self._broadcast_tf(active_odom, ros_stamp)

    def _publish_wheel_states(
        self, wheels: WheelKinematicsSample, stamp: RosTimeMsg
    ) -> None:
        msg = JointState()
        msg.header.stamp = stamp
        msg.header.frame_id = self.config.base_frame
        msg.name = list(WHEEL_JOINT_NAMES)
        msg.position = list(wheels.positions_rad)
        msg.velocity = list(wheels.velocities_radps)
        msg.effort = list(wheels.target_radps)
        self.wheel_pub.publish(msg)

    def _publish_imu(self, sample: ImuSample, stamp: RosTimeMsg) -> None:
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.config.imu_frame
        qx, qy, qz, qw = _yaw_to_quat(sample.yaw_rad)
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.angular_velocity.x = sample.gyroscope[0]
        msg.angular_velocity.y = sample.gyroscope[1]
        msg.angular_velocity.z = sample.yaw_rate
        msg.linear_acceleration.x = sample.acceleration[0]
        msg.linear_acceleration.y = sample.acceleration[1]
        msg.linear_acceleration.z = sample.acceleration[2]
        self.imu_pub.publish(msg)
        if self.imu_compat_pub is not None:
            self.imu_compat_pub.publish(msg)

    def _build_odom_msg(self, odom: OdometrySample, stamp: RosTimeMsg) -> Odometry:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.config.odom_frame
        msg.child_frame_id = self.config.base_frame
        msg.pose.pose.position.x = odom.x
        msg.pose.pose.position.y = odom.y
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quat(odom.yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = odom.linear_x
        msg.twist.twist.linear.y = odom.linear_y
        msg.twist.twist.angular.z = odom.angular_z
        return msg

    def _broadcast_tf(self, odom: OdometrySample, stamp: RosTimeMsg) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.config.odom_frame
        tf_msg.child_frame_id = self.config.base_frame
        tf_msg.transform.translation.x = odom.x
        tf_msg.transform.translation.y = odom.y
        tf_msg.transform.translation.z = 0.0
        qx, qy, qz, qw = _yaw_to_quat(odom.yaw)
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

    def _status_loop(self) -> None:
        if self.latest_feedback is not None:
            bat = Float32()
            bat.data = float(self.latest_feedback.battery_v)
            self.battery_pub.publish(bat)

        state = "OPEN" if self.transport.is_open else "CLOSED"
        vbat = f"{self.latest_feedback.battery_v:.2f}V" if self.latest_feedback else "N/A"
        vx = f"{self.latest_odom.linear_x:+.3f}" if self.latest_odom else "N/A"
        yaw_deg = f"{math.degrees(self.latest_odom.yaw):+.1f}" if self.latest_odom else "N/A"
        self.get_logger().info(
            f"[{state}] rx={self.stats.received} tx={self.stats.transmitted} "
            f"crc_err={self.parser.invalid_frames} gaps={self.parser.seq_gaps} "
            f"vx={vx}m/s yaw={yaw_deg}deg bat={vbat}"
        )

    def stop_and_close(self) -> None:
        """退出时下发停车帧并关闭串口。"""
        try:
            self._send_stop_burst(3)
        except Exception:
            pass
        self.transport.close()
