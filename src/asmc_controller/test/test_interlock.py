"""Run only in an isolated ROS domain. No serial device or motion publisher is needed."""
import math

import pytest
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import SetBool
from asmc_controller.asmc_controller_node import AsmcControllerNode


@pytest.fixture
def controller(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "168")
    rclpy.init(args=[])
    node = AsmcControllerNode()
    node.commands = []
    node._send_command = lambda l, r: node.commands.append((l, r))
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def feed(node):
    od, wheel, imu, slip = Odometry(), JointState(), Imu(), Vector3Stamped()
    od.pose.pose.orientation.w = 1.0
    wheel.velocity = [0.] * 4
    for cb, msg in zip((node._on_odom, node._on_wheels, node._on_imu, node._on_slip),
                       (od, wheel, imu, slip)):
        msg.header.stamp = node.get_clock().now().to_msg()
        cb(msg)


def enable(node, value=True):
    return node._enable(SetBool.Request(data=value), SetBool.Response()).success


@pytest.mark.parametrize("channel", ["imu", "wheel", "odom", "slip"])
def test_fault_latches(controller, channel):
    n = controller
    n.require_slip = True
    assert not enable(n)
    feed(n)
    n._control_loop()
    assert n.commands[-1] == (0, 0)
    assert enable(n)
    n._control_loop()
    assert max(n.commands[-1]) > 0
    ns, rx = n.freshness.last[channel]
    n.freshness.last[channel] = (ns - 1_000_000_000, rx)
    n._control_loop()
    assert not n._armed and n.commands[-1] == (0, 0)
    feed(n)
    n._control_loop()
    assert n.commands[-1] == (0, 0)
    assert enable(n)
    assert enable(n, False) and not n._armed


def test_bad_imu_and_stale_stamp(controller):
    n = controller
    feed(n)
    assert enable(n)
    im = Imu()
    im.header.stamp = n.get_clock().now().to_msg()
    im.angular_velocity.z = math.nan
    n._on_imu(im)
    n._control_loop()
    assert not n._armed
    im.angular_velocity.z = 0.0
    im.header.stamp.sec -= 5
    n._on_imu(im)
    assert not enable(n)


def test_start_pose(controller):
    n = controller
    n.path_source = "figure8"
    n._origin_offset = (1., 2., -0.7)
    r = n._reference(0.)
    assert (r.x, r.y, r.yaw) == pytest.approx(n._origin_offset)
