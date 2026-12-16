# Pan_plan：农田四驱底盘滑移率在线估计与抗滑控制（ROS2 Humble）

本仓库为面向 **RK3588（Ubuntu 22.04 + ROS2 Humble）** 与 **PC（WSL2 Ubuntu 22.04 + ROS2 Humble）** 的完整上位机工程，覆盖从底层串口协议 v2、激光雷达 SLAM/Nav2 导航、PC 端俯拍 AprilTag 真值采集、离线对时与 PyTorch/ONNX 训练，到 RK3588 50 Hz 端侧抗滑闭环与室外大车迁移的全链路。

## 当前实验入口

以[单路面复现计划](docs/paper_reproduction/复现主计划.md)为准。新 PI 已完成定时运动测试。下一步按[定时测距卡](docs/paper_reproduction/定时测距卡.md)验收顶置相机与独立位移。以下目录列出仓库能力，不代表各项已通过实车验证。

## 仓库目录结构

| 路径 | 阶段 | 功能说明 |
| :--- | :---: | :--- |
| `src/delivery_base` | Phase 1 | STM32 协议 v2（230400 bps / 100 Hz / CRC16）串口桥接、四轮累计编码器测速、双里程计 `/odom` & `/odom/raw`、`/wheel_states`、`/cmd_wheel_speeds` |
| `src/delivery_description` | Phase 1 | 100 mm 橡胶胎 URDF/Xacro 模型与传感器坐标链 |
| `src/delivery_bringup` | Phase 1 | 顶层启动入口（`hardware` / `slam` / `nav`） |
| `src/delivery_mapping` / `delivery_navigation` / `vendor/lslidar_*` | Phase 1 | 雷神激光雷达驱动、SLAM Toolbox 建图与 Nav2 选点导航 |
| `src/gt_vision` | Phase 3 | **仅 PC 端**：DCXW100 (720P@30fps MJPG) + `apriltag_ros` (`tag36h11`) + Savitzky-Golay `gt_velocity_node`（发布 `/gt/pose`, `/gt/twist`, `/gt/odom`） |
| `training/` | Phase 3/5 | `extract_bag_to_csv.py`（互相关对时 + 真值滑移率）、`features.py`（Froude 无量纲特征）、`train_and_export.py`（NARX & IMU-GRU 训练与 ONNX 导出）、`eval_closed_loop_bag.py`、`few_shot_finetune.py` |
| `src/slip_estimator` | Phase 4/5 | RK3588 50 Hz ONNX Runtime（CPU FP32）滑移估计节点（发布 `/slip_est` 与 `/slip_est/latency_ms`，室内/室外 YAML 一键切换） |
| `src/asmc_controller` | Phase 4/5 | RK3588 50 Hz 反步法 + 速度级 ASMC 抗滑控制器（支持 `circle` / `figure8` / `nav2_plan` 及 `enable_slip_comp` A/B 对比开关） |
| `docs/` | 全阶段 | 单路面复现计划、测距卡、协议与采集说明 |

## 在 RK3588 上克隆与编译

```bash
git clone https://github.com/TBSJJT/Pan_plan.git
cd Pan_plan
pip3 install onnxruntime pyserial
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 常用启动命令

```bash
# 1. 仅底盘串口联调（蓝牙手驾采数据或检查 /wheel_states /imu/data_raw /odom）
ros2 launch delivery_bringup hardware.launch.py serial_port:=/dev/ttyUSB0 enable_lidar:=false

# 2. PC 端俯拍真值采集（仅在接 DCXW100 摄像头的 PC/WSL2 运行）
ros2 launch gt_vision gt_overhead.launch.py video_device:=/dev/video0

# 3. RK3588 室内抗滑闭环对比实验（圆形 / 8字形；有补偿 vs 无补偿）
ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=true
ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=false
ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=figure8 enable_slip_comp:=true

# 4. 雷达建图 / Nav2 规划路径 + ASMC 抗滑跟踪
ros2 launch delivery_bringup delivery_robot.launch.py mode:=slam serial_port:=/dev/ttyUSB0 enable_rviz:=false
ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=nav2_plan enable_slip_comp:=true

# 5. Phase 5 室外较大底盘迁移（仅切换 env:=outdoor 参数集，零代码改动）
ros2 launch asmc_controller antislip_closed_loop.launch.py env:=outdoor path_source:=circle
```

> **注意**：`src/slip_estimator/models/` 中当前附带的 `.onnx` 为合成数据干跑验证占位权重；正式实车实验前请先按 `docs/phase3_data_capture_guide.md` 采集实车 `ros2 bag` 重新训练并替换模型文件。
