# Pan_plan

四轮移动底盘预测调速试验。ROS 2 上层以 `Twist` 给出车体速度，实车端由 STM32 执行轮速闭环。Gazebo 提供带已知起伏的参考底盘和场景，便于验证上层节点、话题和数据记录。

## 软件包

| 包 | 用途 |
| --- | --- |
| `pan_base` | STM32 串口协议、速度指令、里程计与 IMU 反馈 |
| `pan_description` | 四轮差速参考模型、关节与传感器坐标系 |
| `pan_simulation` | 可选 Gazebo Classic 联调场景和短直线起伏跑道 |

源代码来自 [ROS2_STUDY 的 `3bdfaf4` 快照](https://github.com/TBSJJT/ROS2_STUDY/tree/3bdfaf442b6d1b568df5abae5ce1146c1da4b51e)，保留 Apache-2.0 许可证。

## 实车通信和数据记录

在 Ubuntu 22.04、ROS 2 Humble 工作空间根目录运行。根据实际设备选择串口，启动参数 `serial_port` 和 `cmd_vel_topic` 优先于配置文件中的同项参数。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/pan_base --ignore-src -r -y
colcon build --packages-select pan_base --symlink-install
source install/setup.bash
ros2 launch pan_base hardware.launch.py serial_port:=/dev/ttyUSB0
```

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 车体速度请求。以后可用 `cmd_vel_topic` 指向 MPC 输出 |
| `/stm32_bridge/cmd_vel_sent` | `geometry_msgs/msg/TwistStamped` | 周期串口写入成功时的主机时间戳，以及帧中量化后的速度指令，包括超时置零 |
| `/odom` | `nav_msgs/msg/Odometry` | STM32 回传的车体系速度与航向积分所得的里程计 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 三轴加速度与角速度，放置方式和重力补偿由采集与分析端处理 |

默认纵向软件限幅为 `0.30 m/s`，横向速度为零，偏航软件限幅为 `0.60 rad/s`。这些是联调初值，按当前样车的制动、转向和实验场地核对。三轴限幅均可在 YAML 中调整，设为零时禁用该轴的非零指令。桥接保留 9 字节指令、23 字节反馈及指令和反馈超时置零机制。

现有反馈帧发送车体解算速度、三轴 IMU 和航向角。逐轮转速需要扩展固件反馈或从下位机单独采集。实车 `/odom` 来自轮式解算，松土滑转和端到端车身响应验证需另有独立地速参考。IMU 和里程计的时间戳为主机收帧时间，正式辨识时同时记录外部地速来源与对时方式。

本机 WSL 的虚拟串口测试已通过 `ros2 topic pub` 和 Cyclone DDS 下的 `rclpy` 发布两种方式。若 WSL 中的自写节点能发现话题但收不到数据，可在安装了 Cyclone DDS 的环境中给桥接、上层节点和录包终端统一设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，并使用同一 `ROS_DOMAIN_ID`。

```bash
mkdir -p bags
ros2 bag record -o bags/flat_step_01 \
  /cmd_vel /stm32_bridge/cmd_vel_sent /odom /imu/data_raw
```

## Gazebo 参考跑道

使用已有的 Humble 和 Gazebo Classic 11 环境。给仿真终端使用独立的 ROS 域，新建发布命令的终端使用同一个域。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch pan_simulation gazebo_sim.launch.py gui:=false
```

默认从 `(0, 0)` 朝 `+X` 出发。两个缓坡的最高点位于 `x=1.10 m` 和 `x=2.10 m`，高度分别为 `0.010 m` 和 `0.022 m`。默认话题为 `/cmd_vel`、`/odom`、`/imu/data_raw` 和 `/joint_states`，`/gazebo/model_states` 提供仿真世界中的车体状态。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.12}}'
```

模型沿用旧小车的四轮差速几何作为联调参考。轮距、轮径、质量、接触模型和 IMU 输出按仿真用途设置。正式振动和制动结果以实车测量为准。现有版本可用于跑道联调，后续维护三维环境时按 ROS 发行版选择受支持的 Gazebo。 [Gazebo 官方版本搭配](https://gazebosim.org/docs/latest/ros_installation/)

## 预测调速验证顺序

1. **低速辨识与采集。** 平地测试指令到实际车速的延迟和可用减速度。通过尺寸已知的缓起伏，测量车体的垂向响应。记录的数据用于估计物理模型与约束。
2. **MATLAB 离线闭环。** 用已知路形、已辨识的纵向模型与统一作业约束，验证滚动求解、提前制动和解不可行时的行为。需要模块化建模时再用 Simulink 搭执行器与传感器模型。 [MathWorks 控制器仿真](https://www.mathworks.com/help/mpc/simulation.html)
3. **Gazebo 软件联调。** 上层 ROS 2 节点在参考跑道验证话题、`/clock`、求解周期、路形切换和日志，采集后续可回放的数据。
4. **已知路形实车。** 首先输入测好的路形，比较预测和实测的冲击位置及幅值。通过后接入前视地形测量，再做混合路面对照。

## 构建检查

```bash
colcon test
colcon test-result --verbose
gz sdf -k src/pan_simulation/worlds/rough_track.world
```
