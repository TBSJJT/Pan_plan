#!/usr/bin/env bash
# Local recording only. Never sends motor commands.
set -eo pipefail
mode=${1:?mode: wheel, robot, gt, both}
out=${2:?output bag directory required}
[[ ! -e "$out" ]] || { echo "Bag already exists: $out" >&2; exit 1; }
robot=(/wheel_states /imu/data_raw /odom /odom/raw /chassis/battery)
gt=(/gt/pose /gt/twist /gt/odom /overhead/camera_info /tf)
case "$mode" in
 wheel) required=(/wheel_states); topics=(/wheel_states /imu/data_raw) ;;
 robot) required=(/wheel_states /imu/data_raw); topics=("${robot[@]}" /cmd_vel /cmd_wheel_speeds) ;;
 gt) required=(/gt/pose /gt/twist); topics=("${gt[@]}") ;;
 both) required=(/wheel_states /imu/data_raw /gt/pose /gt/twist); topics=("${robot[@]}" "${gt[@]}" /cmd_vel /cmd_wheel_speeds) ;;
 *) echo "Expected wheel, robot, gt or both" >&2; exit 2 ;;
esac
python3 - "${required[@]}" <<'PY_CHECK'
import sys,time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TwistStamped
from sensor_msgs.msg import Imu,JointState

types={"/wheel_states":JointState,"/imu/data_raw":Imu,"/gt/pose":PoseStamped,"/gt/twist":TwistStamped}
pending=set(sys.argv[1:])
rclpy.init(args=[])
n=rclpy.create_node("p1_record_check")
for topic in tuple(pending):
    n.create_subscription(types[topic],topic,lambda msg,k=topic:pending.discard(k),qos_profile_sensor_data)
end=time.monotonic()+8
while pending and time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.2)
n.destroy_node()
rclpy.shutdown()
if pending:
    sys.exit("No samples, check publishers and ROS domain: "+str(sorted(pending)))
PY_CHECK
mkdir -p "$(dirname "$out")"
exec ros2 bag record -s sqlite3 -o "$out" "${topics[@]}"
