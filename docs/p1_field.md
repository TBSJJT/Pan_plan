# P1｜顶置真值、底盘标定和第一批录包

2026-12-12 · 室内四轮滑移转向小车 · ROS 2 Humble · PC 与 RK3588 各录一包

**第一天只验证能不能测准。** 先做静止、尺量直线、左右转向、低附着试采。真值仅作离线标注和评价。保持抗滑控制器、导航和自动运动关闭，不使用合成模型上车。脚本均不发送运动指令。

## 0　上场前准备

- [ ] DCXW100、短 USB 数据线、约 2.1 m 顶置支架、可靠固定件与防坠绳。清空运动区，架空检查遥控停车与独立断电，安排一人只负责停车。相机正对地面，支架避开车和人。
- [ ] 软尺或钢卷尺、角尺、胶带、水平仪、满载电池和固定载荷。标出直线起终点，预留刹停空间。先确认相机画面能同时覆盖标记和整个车顶标签，视野不足时缩短测距并按实测填写。
- [ ] 用浏览器打印工具包里的 [棋盘格](../tools/p1/checkerboard.html) 和 [36h11 ID 0](../tools/p1/tag36h11_0.html)。A4 横向、实际大小 100%、无页眉页脚，哑光纸贴平板。棋盘是 10×7 格，9×6 内角点，名义格长 25 mm。横向十格长度除以十，纵向七格长度除以七，比例不一致就重印。标签量黑框外沿，名义 100 mm，不含白边，白边保留。
- [ ] 建立试次表，记录日期、操作者、轮胎、胎压或压缩量、轮距、轴距、质量、电池电压、地面、命令来源、相机高度、曝光、文件名、版本和异常。每次只改一个条件。

## 1　Windows 与 WSL2 接相机

本机检查时 Windows 只列出 HD Webcam，WSL 未见视频设备。先插拔 DCXW100 比对设备列表，不能只靠名称猜 BUSID。Windows 如未安装 usbipd-win，可在管理员 PowerShell 中执行第一行。安装可能要求重启。先开一个 WSL 终端保持运行。

```powershell
winget install --interactive --exact dorssel.usbipd-win
usbipd list
# 将下行中的 1-4 换成对照插拔得到的真实编号。bind 首次需要管理员权限。
$bus = "1-4"
usbipd bind --busid $bus
usbipd attach --wsl --busid $bus
usbipd list
```

每个 PC 终端都进入下列目录并加载环境。只在 PC 用此脚本，默认本机隔离，避免跨机传整幅图。WSL 环境已在项目 build 目录准备视觉依赖。若重建后丢失，可用 `bash tools/p1/prepare_vision.sh` 恢复。当前镜像若出现代理握手错误，可仅对该次执行 `P1_DIRECT=1 bash tools/p1/prepare_vision.sh`。脚本针对已有 ROS Humble、OpenCV 和 Cyclone DDS 的这台 WSL2。可另用系统包安装 `ros-humble-usb-cam ros-humble-apriltag-ros ros-humble-image-proc ros-humble-rmw-cyclonedds-cpp python3-opencv v4l-utils`。

```bash
cd ~/projects/Pan_plan
source tools/p1/env.sh
ls -l /dev/video*
bash tools/p1/check_camera.sh /dev/video0
```

- [ ] 检查格式 MJPG、1280×720、30 fps。脚本预热 10 帧后读 150 帧，低于 27 Hz 先排查带宽、光照和曝光。多个节点时选支持 MJPG 的采集节点。权限不足时检查 video 组，加入组后重开会话。无设备时核对 USB 直通、`lsusb` 和 `sudo modprobe uvcvideo`。
- [ ] 用 `v4l2-ctl -d /dev/video0 --list-ctrls-menus` 核对可写项和枚举值。默认 mono 采集沿用设备设置，先在标签高度对焦，固定支架、焦点和曝光，避免拖影。仅在设备支持且枚举含义一致时设置手动曝光和 50 Hz 防闪烁，记录实际读回值。重新插拔后复核。不要套用其他相机的曝光编号。

## 2　棋盘格内参

关闭占用相机的应用。以下按录像设备 0、实测格长 0.025 m 举例。使用 WSLg 图形窗口，采集时不要同时启动真值节点。

```bash
ros2 run gt_vision calibrate_checkerboard --device 0 --cols 9 --rows 6 \
  --square 0.025 --samples 25 --out "$HOME/.ros/camera_info/dcxw100_overhead.yaml"
cat ~/.ros/camera_info/dcxw100_overhead.quality.yaml
```

- [ ] 棋盘靠近镜头到角点清晰且完整，保持镜头焦点不变。让棋盘覆盖画面中央、四角、四边，变化距离和两个方向的倾斜角。每次静止，识别全部角点后按空格。按 q 提前结束会用已采集的帧计算，少于 8 帧会失败，正式建议 20～30 个不同姿态。
- [ ] 保存内参和质量文件。初筛建议重投影 RMS 不高于 0.5 px。若明显偏大先查板面翘曲、打印比例、运动模糊及视场覆盖。RMS 合格后还要尺量验证。禁止用仓库占位内参。分辨率、裁剪或焦点改变后重标。

## 3　真值链路与现场验收

车体系 X 向前、Y 向左、逆时针为正。标签尽量水平置于两轴和两侧轮中心线交点的正上方。下例假定黑框实测 0.100 m、同心、朝向对齐。标签在车心前 20 mm、左 5 mm 时填 `tag_x_m:=0.020 tag_y_m:=0.005`。航向修正量等于车头航向减标签 +X 航向，单位 rad。该实现假设光轴垂直且地面平整，未自动估计相机倾角，视场边缘尺度不一致必须先整改。

```bash
# PC 终端 A
ros2 launch gt_vision gt_overhead.launch.py video_device:=/dev/video0 \
  tag_size_m:=0.100 tag_x_m:=0.0 tag_y_m:=0.0 tag_yaw_offset_rad:=0.0
# PC 终端 B，先 source tools/p1/env.sh。每项看完按 Ctrl+C 退出
ros2 topic hz /gt/pose
ros2 topic hz /gt/twist
ros2 service call /gt/reset_origin std_srvs/srv/Trigger '{}'
bash tools/p1/record.sh gt bags/static01
# 静止 20 s，Ctrl+C，等 Recording stopped 再运行
python3 tools/p1/quality.py --gt bags/static01 --static --out qc/static01.json
```

默认链路为 V4L2 MJPG → 解码为 mono8 → image_proc 校正 → apriltag_ros → TF → /gt/pose、/gt/twist。可选 `backend:=usb_cam` 走彩色驱动，但本机 RGB 大帧测试曾出现掉帧，切换后重新验收。不要长期开着原图预览。默认时间戳取抓帧时刻，包含相机自身延迟。

| 检查 | 操作 | 建议的试采判据 |
|---|---|---|
| 连续性 | 静止及移动各看一遍 | 真值平均至少 25 Hz，目标接近 30 Hz，间隔不超过 150 ms |
| 静止噪声 | 看静止速度 P95 和位置标准差 | 与最小目标速度差比较。0.2 m/s 下 5% 只相差 0.01 m/s，若噪声接近此量级，暂不报告低滑移精度 |
| 尺度和轴向 | 同高度沿车头平移 1 m，中心和边缘各重复，单独录 gt 包后运行 quality.py --gt 包路径 | net_xy_m 近似 [+1,0]，距离误差先以 1% 为试采目标。侧移向左时 Y 增大 |
| 转向 | 逆时针转 90°，核对 IMU 与相机；围绕标记车心原地转动 | 左转两者角速度为正。车心若明显画圆，先查标签偏置、转动中心和相机垂直度 |

上述阈值是本项目初筛建议。起点清零要在静止、标签稳定时做，录包过程中禁止清零。滤波与标记遮挡可能产生延迟，50 Hz 插值不会增加相机的原始时间分辨率。

## 4　底盘标定

车端仅运行一份硬件桥接，禁用雷达和自动控制。工具包中的 `tools/p1/record.sh` 也要放在车端项目同一相对路径；未推送的本地代码不会自动出现在 RK3588。车端另开终端录包时也要加载 ROS 及工作区环境，两个终端保持同一域和中间件。

```bash
cd /userdata/iceice/Pan_plan
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch delivery_bringup hardware.launch.py serial_port:=/dev/ttyUSB0 enable_lidar:=false
# 车端另一终端，加载上述环境后逐次录制，按 Ctrl+C 结束每一包
bash tools/p1/record.sh wheel bags/fwd01
```

1. 按实际载荷测量左右轮接地中心间距 B、轴距和总质量。架空逐轮转一圈，确认 /wheel_states.position 增量约为 2π rad、前进同号。先排除编码器参数和极性问题。
2. 每包只有一次动作，动作首尾各静止至少 1 s。干燥平地直线前进、倒退各 3 次，每次约 2 m。若手推有拖轮，改用低速遥控。以实际尺量位移为准，不能用里程计代替。
3. 左右原地慢转各 3 次，用独立地标、量角或已验收且解包裹的相机航向确定累计角度。整圈应记录 ±360°，不要直接相减首尾归一化航向。再做两种半径的匀速圆弧，记录实际转角。滑移转向的 χ 可能随曲率和地面改变。
4. 将完整 bag 目录连同 metadata.yaml 复制到 PC 仓库的 bags 下。把清单模板复制到仓库根，按实测填有符号的米或度。袋路径相对清单文件。圆弧用 `arc,bags/arc01,180` 一类行，180 仅作格式示例。

```bash
cp tools/p1/trials.example.csv trials.csv
# 编辑 trials.csv 后执行，本车实测物理轮距 B 为 0.250 m
python3 tools/p1/chassis.py trials.csv --track 0.250 --out calibration/run01
```

脚本按关节名读取四轮，取首尾各 0.5 s 的中位数差。每趟 R_eff = 有符号距离 / 四轮平均角增量。每趟 χ = R_eff × (右侧平均角增量 − 左侧平均角增量) / (B × 实际转角弧度)。半径取中位数，χ 优先取圆弧中位数，只有原地转时给临时值。复核逐趟结果和极差；方向分组差异大时查轮径、拖轮与地面，禁止直接平均掩盖差异。

输出 calibration.json 和 3 份候选 YAML，已有目录不会被覆盖。复核后同步桥接、估计器、控制器与固件半径和半轮距，按需重编烧录。实测外廓另改 URDF 和 Nav2。候选文件不会自动生效。标定包及调参包不要混入正式测试集。

## 5　首批双机录包

- [ ] 两机先检查 `date +%s.%N`、`timedatectl status`，有 chrony 时看 `chronyc tracking`。建议先把时差压到 0.1 s 内。互相关搜索约 ±2 s，只估常量偏移，不能修复任意时漂。PC 环境默认与车端隔离。
- [ ] PC 先录 gt，车端再录 robot。两端均显示 Recording 后开始。首尾各留 2 s 静止并加入一长一短、间隔不同的左右转向，主试验约 40～60 s。结束先停车，再分别 Ctrl+C。不得使用完全相同的周期转向做唯一同步信号。
- [ ] 01 干地直线及平缓加减速，02 干地左右圆弧，03 安全可控的低附着直线。每类先试一包，逐包质检，再各补至至少 3 次。首次无需沙槽、拖载或高速 8 字。蓝牙遥控时 /cmd_vel 可能为空，/wheel_states.effort 是 PI 目标角速度而非电机力矩。

```bash
# PC
bash tools/p1/record.sh gt bags/dry01_gt
# RK3588
bash tools/p1/record.sh robot bags/dry01_robot
# 把车端整包复制到 PC 后
ros2 bag info bags/dry01_robot
ros2 bag info bags/dry01_gt
python3 tools/p1/quality.py --robot bags/dry01_robot --gt bags/dry01_gt --out qc/dry01.json
# 复核后自动读取本次标定值，输出至独立试采目录
read R B < <(python3 -c 'import json; d=json.load(open("calibration/run01/calibration.json")); print(d["wheel_radius_m"],d["track_width_m"])')
python3 training/extract_bag_to_csv.py --robot-bag bags/dry01_robot --gt-bag bags/dry01_gt \
  --wheel-radius "$R" --track-width "$B" --out training/data_real/pilot/dry01.csv
```

检查 review、有效重叠时间、yaw_corr、gt_lag_s、half_lags_s。初筛取轮速和 IMU 至少 90 Hz、角速度相关系数至少 0.75、两半段偏移差不超过 30 ms。弱激励、相关峰贴边、时漂、长缺口应复查或重录。纯静止包用 --static，纯直线尺量包只用 --gt。确认时间同步后才考虑 --no-xcorr。低滑移、空转、倒车分别检查 valid_r、valid_l、valid_beta。正式数据按整趟拆分，保留独立测试试次。

**结束后保留**原始双包、相机内参及质量文件、标签尺寸和偏置、trials.csv、calibration.json、试采 CSV、QC 报告、异常记录。回到 Windows 使用 `usbipd detach --busid $bus` 释放设备。

接口依据可查 [微软 WSL USB 直通](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)、[AprilTag ROS 2 参数与输入](https://github.com/christianrauch/apriltag_ros) 和 [Humble 图像校正实现](https://github.com/ros-perception/image_pipeline/blob/humble/image_proc/src/rectify.cpp)。
