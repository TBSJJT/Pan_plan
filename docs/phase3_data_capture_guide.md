# Phase 3 室内俯拍真值采集与滑移模型训练手册

## 1. PC 端 (WSL2) 挂载 DCXW100 摄像头与依赖安装

### 1.1 安装 ROS2 视觉包（仅 PC 端 WSL2，绝不装到 RK3588）
```bash
sudo apt update
sudo apt install -y ros-humble-usb-cam ros-humble-apriltag-ros ros-humble-camera-calibration
```

### 1.2 Windows 11 将 DCXW100 直通进 WSL2
在 Windows 管理员 PowerShell 中运行：
```powershell
winget install --interactive --exact dorssel.usbipd-win
usbipd list
# 找到 DCXW100 / OV9732 对应的 BUSID（如 1-4）
usbipd bind --busid 1-4
usbipd attach --wsl --busid 1-4
```
随后在 WSL2 终端确认生成 `/dev/video0` 且支持 MJPG 720P@30fps：
```bash
v4l2-ctl --device=/dev/video0 --list-formats-ext
```

### 1.3 焦距固定与棋盘格内参标定
1. 将 DCXW100 架在 2.1 m 横臂支架上（底座压水瓶配重），手动拧清对焦到地面 10×10 cm 哑光纸 `tag36h11`（ID=0）清晰锐利后用胶水固定镜头。
2. 运行标定工具生成内参 YAML：
```bash
source /opt/ros/humble/setup.bash
source ~/projects/Pan_plan/install/setup.bash
ros2 run gt_vision calibrate_checkerboard --device 0 --cols 9 --rows 6 --square 0.025   --out ~/projects/Pan_plan/src/gt_vision/config/camera_info_dcxw100.yaml
```

---

## 2. 室内多工况造滑移数据采集流程

1. **开启 PC 端俯拍真值链路**：
```bash
ros2 launch gt_vision gt_overhead.launch.py video_device:=/dev/video0
# 车体静止放在起点时，可随时重置世界原点 (0,0,0)：
ros2 service call /gt/reset_origin std_srvs/srv/Trigger {}
```
2. **开启 RK3588 端底盘桥接**（支持 ROS2 控制或按 STM32 按键切到 `M:BT` 蓝牙手驾，100 Hz 遥测均照常上传）：
```bash
ros2 launch delivery_bringup hardware.launch.py serial_port:=/dev/ttyUSB0 enable_lidar:=false
```
3. **同步录包（推荐涵盖 5 类工况，每组 40~60 秒，主动覆盖 0%~75% 滑移区间）**：
   - `dry_baseline`：干地面直线/圆/8字（低滑移 0~8%）
   - `soap_water`：光滑地面洒肥皂水/铺塑料膜（中滑移 15~45%）
   - `sand_sled`：2.5 cm 薄沙槽 + 拖轻量沙袋雪橇（高滑移 35~75%）
   - `split_mu`：左侧干地 + 右侧肥皂水/塑料膜（强不对称打滑）
   - `accel_bursts`：急加速/急刹/原地急转（正负滑移与大侧偏角）
```bash
# 同局域网同 ROS_DOMAIN_ID 合一录包（或 RK3588 与 PC 分别录包）
ros2 bag record -o bags/run_soap_01   /wheel_states /imu/data_raw /odom/raw /cmd_vel /gt/pose /gt/twist
```

---

## 3. 离线对时、真值计算与 PyTorch 训练 / ONNX 导出

```bash
# 1. 从 bag 自动互相关对时并导出 50 Hz 训练 CSV（双包时加 --gt-bag bags/pc_gt_01）
source /opt/ros/humble/setup.bash
python3 ~/projects/Pan_plan/training/extract_bag_to_csv.py   --robot-bag bags/run_soap_01 --out ~/projects/Pan_plan/training/data_real/train/run_soap_01.csv   --wheel-radius 0.050 --track-width 0.266

# 2. 训练 NARX 基线 + 无量纲 IMU 残差 GRU，并导出 FP32 ONNX 与推理延迟测试
cd ~/projects/Pan_plan/training
~/.venvs/rknn_env/bin/python train_and_export.py   --data-dir data_real --out-dir artifacts_real --epochs 140
python3 plot_eval.py artifacts_real/eval_slip_comparison.npz
```
