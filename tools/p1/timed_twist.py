#!/usr/bin/env python3
"""One timed ROS 2 Twist profile. No serial access. Preview unless --execute."""
import argparse
import math
import signal
import time

DT = 0.02
HALF = 0.2015  # informational wheel predictions only, indoor STM32 profile
TIMEOUT = 0.15


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--vx", type=float, required=True, help="plateau forward velocity [m/s]")
    p.add_argument("--wz", type=float, required=True, help="plateau yaw rate [rad/s], positive left")
    p.add_argument("--duration", type=float, required=True, help="total seconds, including both ramps")
    p.add_argument("--ramp", type=float, default=0.5, help="seconds per linear ramp")
    p.add_argument("--execute", action="store_true", help="send commands on the local robot ROS graph")
    a = p.parse_args(argv)
    if not all(math.isfinite(x) for x in (a.vx, a.wz, a.duration, a.ramp)):
        p.error("all values must be finite")
    if abs(a.vx) > .35 or abs(a.wz) > 1.2 or abs(a.vx) + HALF * abs(a.wz) > .60:
        p.error("pilot limits: |vx| <= .35, |wz| <= 1.2, |wheel| <= .60")
    if not round(a.vx*1000) and not round(a.wz*1000):
        p.error("command below v2 frame resolution")
    if not .2 <= a.ramp <= a.duration/2 or a.duration > 60:
        p.error("require .2 <= ramp <= duration/2 and duration <= 60 s")
    return a


def profile(a, t):
    gain = max(0., min(1., t/a.ramp, (a.duration-t)/a.ramp))
    return gain*a.vx, gain*a.wz


def preview(a):
    area = a.duration - a.ramp
    print(f"vx={a.vx:.4f} m/s  wz={a.wz:.4f} rad/s  duration={a.duration:g} s "
          f"(two {a.ramp:g} s ramps included)")
    print(f"Nominal only: signed arc length={a.vx*area:.4f} m  yaw={math.degrees(a.wz*area):.2f} deg "
          f"radius={abs(a.vx/a.wz) if a.wz else math.inf:.4f} m")
    print(f"STM32 model: left={a.vx-HALF*a.wz:.4f}, right={a.vx+HALF*a.wz:.4f} m/s", flush=True)


def run(a):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu, JointState
    from rclpy.qos import qos_profile_sensor_data

    # Keep the ROS context alive long enough to send a zero burst on Ctrl+C.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("p1_timed_twist")
    stopped = False
    def interrupt(*_):
        nonlocal stopped
        stopped = True
    saved = {s: signal.signal(s, interrupt) for s in (signal.SIGINT, signal.SIGTERM)}
    last = {}
    def receive(key, msg, values):
        now = node.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (len(values) != (4 if key == "wheels" else 1) or
                not all(map(math.isfinite, values)) or not 0 <= now-stamp <= TIMEOUT*1e9):
            last.pop(key, None)
        elif key not in last or stamp > last[key][0]:
            last[key] = stamp, time.monotonic(), values

    node.create_subscription(JointState, "/wheel_states",
                             lambda m: receive("wheels", m, m.velocity), qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu/data_raw",
                             lambda m: receive("imu", m, [m.angular_velocity.z]), qos_profile_sensor_data)
    pub = node.create_publisher(Twist, "/cmd_vel", 1)
    def check():
        if stopped:
            raise RuntimeError("operator interrupt")
        if node.count_publishers("/cmd_wheel_speeds") or node.count_publishers("/cmd_vel") != 1:
            raise RuntimeError("competing command source or missing local publisher")
        if not any(s.node_name == "stm32_bridge" for s in node.get_subscriptions_info_by_topic("/cmd_vel")):
            raise RuntimeError("no stm32_bridge subscriber")
        now = time.monotonic()
        if not all(k in last and now-last[k][1] <= TIMEOUT and
                   0 <= node.get_clock().now().nanoseconds-last[k][0] <= TIMEOUT*1e9
                   for k in ("wheels", "imu")):
            raise RuntimeError("missing/stale wheel or IMU feedback")

    def pump(until):
        while not stopped and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=max(0., min(.01, until-time.monotonic())))

    active = False
    try:
        pump(time.monotonic()+1.5)
        check()
        for _ in range(15):
            pump(time.monotonic()+DT)
            check()
            if max(map(abs, last["wheels"][2])) > .25 or abs(last["imu"][2][0]) > .08:
                raise RuntimeError("robot must start stationary")
        print("Starting one profile on /cmd_vel", flush=True)
        start = due = time.monotonic()
        active = True
        while True:
            pump(due)
            check()
            now = time.monotonic()
            if now-due > .08:
                raise RuntimeError("command deadline missed")
            if now-start >= a.duration:
                break
            msg = Twist()
            msg.linear.x, msg.angular.z = profile(a, now-start)
            pub.publish(msg)
            due = min(start+a.duration, max(due+DT, now+DT*.5))
    finally:
        try:
            if active:
                for _ in range(18):
                    pub.publish(Twist())
                    time.sleep(DT)
                print("Sent stop commands. Verify standstill and measure actual displacement.", flush=True)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            for sig, fn in saved.items():
                signal.signal(sig, fn)


if __name__ == "__main__":
    args = parse()
    preview(args)
    if args.execute:
        try:
            run(args)
        except RuntimeError as exc:
            raise SystemExit(f"ABORT: {exc}")
    else:
        print("PREVIEW ONLY. No ROS commands sent.")
