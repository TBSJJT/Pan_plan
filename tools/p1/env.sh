#!/usr/bin/env bash
P1_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/humble/setup.bash || return 1
source "$P1_ROOT/install/setup.bash" || return 1
prefix="$P1_ROOT/build/p1-check/debs/local/opt/ros/humble"
if [[ -f "$prefix/lib/apriltag_ros/apriltag_node" ]]; then
  export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
  export LD_LIBRARY_PATH="$prefix/lib:$prefix/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
  export PYTHONPATH="$prefix/local/lib/python3.10/dist-packages:$prefix/lib/python3.10/site-packages:$PYTHONPATH"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=126
export CYCLONEDDS_URI="file://$P1_ROOT/tools/p1/cyclone.xml"
