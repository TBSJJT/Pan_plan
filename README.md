# Pan_plan：农田四驱底盘滑移率在线估计与抗滑控制（ROS2 Humble）

本仓库为面向 RK3588（Ubuntu 22.04 + ROS2 Humble）与 PC（WSL2 Ubuntu 22.04 + ROS2 Humble）的上位机核心工作空间，在原有 `ROS2_STUDY` 雷达建图与 Nav2 导航框架基础上，升级适配 **100 mm 橡胶胎四驱滑移转向底盘**、**STM32 协议 v2（230400 bps / 100 Hz / CRC16）** 以及后续滑移估计与 ASMC 抗滑控制。

## 工作空间结构

| 路径 | 功能说明 |
| :--- | :--- |
| `src/delivery_base` | STM32 协议 v2 串口桥接（100 Hz 四轮累计编码器测速、STM32 硬件时钟同步、双里程计 `/odom` & `/odom/raw`、`/wheel_states`、`/imu/data_raw` & `/imu/data`、`/cmd_vel` & `/cmd_wheel_speeds`） |
| `src/delivery_description` | 100 mm 橡胶胎 URDF/Xacro 模型与传感器坐标系（`base_footprint -> base_link -> laser_link / imu_link`） |
| `src/delivery_bringup` | 实车顶层启动入口（`hardware` / `slam` / `nav` 模式，默认串口 `230400 bps`） |
| `src/delivery_mapping` | SLAM Toolbox 实时建图配置与启动 |
| `src/delivery_navigation` | AMCL 定位 + Nav2 路径规划与选点导航配置 |
| `src/vendor/lslidar_*` | 雷神激光雷达驱动与消息包 |
| `docs/` | 课题设计交接文档、仓库审计与协议 v2 标定手册 |

## 在 RK3588 / WSL2 上编译与运行

```bash
git clone https://github.com/TBSJJT/Pan_plan.git
cd Pan_plan
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 1. 仅启动底盘 + 激光雷达（数据采集与抗滑闭环控制）
ros2 launch delivery_bringup hardware.launch.py serial_port:=/dev/ttyUSB0 enable_lidar:=false

# 2. 启动激光雷达建图（SLAM）
ros2 launch delivery_bringup delivery_robot.launch.py mode:=slam serial_port:=/dev/ttyUSB0 enable_rviz:=false

# 3. 启动已有地图导航（Nav2 选点执行）
ros2 launch delivery_bringup delivery_robot.launch.py mode:=nav serial_port:=/dev/ttyUSB0 enable_rviz:=false
```

## 核心话题接口（100 Hz）

- `/wheel_states` (`sensor_msgs/JointState`): 四轮累计转角 (rad)、滑动窗口差分角速度 (rad/s)、PI 目标角速度 (rad/s)
- `/imu/data_raw` 与 `/imu/data` (`sensor_msgs/Imu`): ICM20602 国际单位制三轴加速度、零偏校正角速度与 Mahony 航向
- `/odom/raw` (`nav_msgs/Odometry`): 无滑移补偿纯轮速+IMU 基线里程计
- `/odom` (`nav_msgs/Odometry`): 主控里程计（订阅 `/slip_est` 时自动叠加纵向滑移率与侧偏角补偿）
- `/cmd_vel` (`geometry_msgs/Twist`): 车体速度指令（协议 v2 `0x10`）
- `/cmd_wheel_speeds` (`std_msgs/Float64MultiArray`): 左右侧直接目标线速度 `[v_left, v_right]`（协议 v2 `0x11`，供 ASMC 使用）
- `/slip_est` (`geometry_msgs/Vector3Stamped`): 在线滑移估计输入 `[s_r, s_l, beta_rad]`
