# 项目交接文档（Agent Handoff）：农田四驱底盘滑移率在线估计与抗滑控制

> **最后更新时间**：2026-12-11
> **文档用途**：供后续接手的 AI 开发 Agent 在零历史对话上下文条件下，快速掌握课题背景、已锁定的架构决策、双系统代码/工具链位置、协议字节规范、当前真实硬件进展、**尚未标定的占位项**以及下一步标准执行流程（SOP）。
> **接手 Agent 首要准则**：
> 1. 回答用户一律使用**中文**（专有名词、代码标识符、路径和命令除外）。
> 2. 删除或重构用户原有模块前，**必须先静态核查调用链并征得用户同意**（如 STM32 蓝牙遥控、WS2812、ROS2 雷达建图与 Nav2 体系均需保留）。
> 3. **严禁再编造拍脑袋噪声在纯虚拟仿真里“自己出题自己考”**；后续模型训练权重与控制器精调必须基于实车标定与实车采集的 `ros2 bag` 数据推进。

---

## 1. 课题背景、复刻基准与已锁定的顶层决策

### 1.1 课题目标与两阶段验证策略
* **目标定位**：硕士毕业论文课题，核心诉求是**技术路线成熟、实车闭环稳定可复现、图表对比有说服力**。
* **基准论文**：M. H. Korayem, M. Safarbali, N. Yousefi Lademakhi, *"Adaptive robust control with slipping parameters estimation based on intelligent learning for wheeled mobile robot"*, **ISA Transactions**, Vol. 147, pp. 577–589, 2024（DOI: `10.1016/j.isatra.2024.02.008`）。
  * **核实结论**：原作者开源仓库 `mahdi7700/ASMC`（含 `Results.zip` 中的 `data.mat`）**仅包含解析给定滑移函数的 MATLAB 力矩级仿真脚本**，**未开源任何实车实验数据，也未开源 NARX 训练/推理代码**。
* **两阶段实验篇幅**：
  1. **主力阶段（室内缩比四驱车，占论文实验 75%~80%）**：在 20×30 cm 100 mm 橡胶越野胎四驱底盘 + RK3588 + STM32F407 上，利用 PC 端 2.1 m 俯拍相机 + AprilTag 获取地面真值，完成多工况滑移估计模型训练（Korayem NARX 基线 vs 融合无量纲 IMU 物理残差的轻量级 GRU）与 50 Hz 反步法 + 速度级自适应滑模（ASMC）抗滑轨迹跟踪闭环对比实验。
  2. **拓展阶段（室外较大底盘，占论文实验 20%~25%）**：仅通过切换 ROS2 YAML 几何参数（无需改源码），配合 10~20 Hz RTK-GNSS 作为室外裁判，验证无量纲特征的零样本（Zero-shot）或 3~5 分钟小样本微调（Few-shot）跨尺度迁移趋势。

### 1.2 已与用户对齐并锁定的关键架构决策（切勿回退）
1. **明确裁剪项（严禁引入）**：
   * 不做视觉地形分类；
   * 不做 Gazebo / RecurDyn / DEM-MBD 3D 软土物理仿真（只用 MATLAB / Python 纯数值仿真）；
   * **不转 RKNN NPU**：滑移估计网络极小（`< 20 KB`），直接在 RK3588 CPU 跑 `onnxruntime` FP32（实测单帧 `~0.014~0.15 ms`）。
2. **STM32 下位机架构**：
   * **不迁移 FreeRTOS**：保留 `TIM7` 1 kHz 硬件定时中断（每 5 ms / 200 Hz 硬实时执行四路编码器读取 + 带死区前馈的增量式 PI + PWM 更新）+ 前台 10 ms (100 Hz) ICM20602 软件 SPI 读取、零偏卡尔曼（带 ZARU 静止锁零）、Mahony 姿态解算与串口协议 v2 同拍上传。
   * **保留蓝牙遥控（`USART1`, 9600 bps）**：已从旧麦轮横移逻辑改造为四驱橡胶轮滑移转向差速遥控（带 IMU PD 直线航向保持）；按板载按键可在 `M:ROSv2` 与 `M:BT` 间切换，且**蓝牙手驾模式下 `USART3` 100 Hz 遥测帧照常上传 RK3588**（方便手驾造滑移数据时直接录 `ros2 bag`）。
   * **保留 WS2812 代码但不默认初始化**：`main.c` 中 `ws2812_enabled = 0U`，避免阻塞 100 Hz IMU 时序。
3. **ROS2 上位机架构**：
   * **完整保留雷达 SLAM 与 Nav2 导航生态**：在原 `ROS2_STUDY` 骨架上原地升级 `delivery_base`，严格保持 TF 坐标链 `map -> odom -> base_footprint -> base_link -> laser_link / imu_link` 与话题 `/cmd_vel`、`/odom`、`/imu/data_raw`，使雷神雷达驱动（`lslidar_driver`）、`slam_toolbox` 建图、AMCL + Nav2 选点导航随时可用；同时 `asmc_controller_node` 支持订阅 Nav2 `/plan` 全局路径进行抗滑跟踪。
   * **闭环反馈源锁定**：控制器闭环反馈**严格仅使用车端自主里程计 `/odom`**（无补偿组用纯轮速+IMU，补偿组在 `delivery_base` 内按 $v_{R,L}(1-\hat{s}_{r,l})$ 与侧偏角 $\hat{\beta}$ 在线修正 `/odom`）；**PC 俯拍相机（`/gt/pose`, `/gt/twist`）与室外 RTK 仅作离线训练标签和真值评估“裁判”，绝不接入控制反馈环**。
   * **控制器输出层级锁定**：理论章节采用力矩级 ASMC（含改进 Dugoff 轮胎力）；实车与速度级仿真统一对接 STM32 速度 PI 环，由 RK3588 50 Hz 下发左右侧目标轮缘线速度 `[v_left, v_right]`（协议 v2 `0x11` 帧），规避实车难以辨识的轮胎刚度 $C_a, C_b$ 与转动惯量。

---

## 2. 双系统工作区拓扑、代码仓库与工具链清单

本项目跨越 **Windows 主机**（负责 Keil STM32 编译烧录、MATLAB R2024b 仿真）、**本机 WSL2 Ubuntu 22.04**（负责 ROS2 Humble 开发、测试、PyTorch 训练导出与 Git 推送）以及 **车端 RK3588**。

### 2.1 目录与仓库映射

| 所在环境 | 绝对路径 | Git 状态 / 分支 | 内容与职责 |
| :--- | :--- | :--- | :--- |
| **Windows 工作区根** | `d:\Agent\fzl_project\pan_plan` | 本地总目录 | 存放 `sim_matlab/`、`sim_python/`、`docs/` 及 `upstream/` 三个子仓 |
| **STM32 固件仓 (Win)** | `d:\Agent\fzl_project\pan_plan\upstream\GasRobot_STM32` | 分支 `feature/skid-steer-v2`（本地修改已编译，未 push 原仓） | STM32F407 标准库固件，Keil 工程 `USER\LED.uvprojx`，烧录产物 `OBJ\LED.hex` |
| **MATLAB 仿真 (Win)** | `d:\Agent\fzl_project\pan_plan\sim_matlab` | 本地目录 | Phase 2 力矩级 + 速度级仿真脚本与 4 张 300 dpi 论文对比图 (`figures/*.png`) |
| **Python 仿真 (Win)** | `d:\Agent\fzl_project\pan_plan\sim_python` | 本地目录 | 与 MATLAB 逐方程对齐的 Python 仿真（确定性组数值一致到小数点后 4 位） |
| **ROS2 主仓 (WSL2)** | `/home/iceice/projects/Pan_plan` | 远端 `git@github.com:TBSJJT/Pan_plan.git` (`main` 分支，最新 `1ef7496`) | **上位机唯一主仓库**：含全部 10 个 ROS2 包（`src/`）、训练/评估脚本（`training/`）与文档（`docs/`） |
| **车端主控 (RK3588)** | `/userdata/iceice/Pan_plan` (`iceice@picopc`) | 克隆自 `TBSJJT/Pan_plan` `main` | 实车运行环境（Ubuntu 22.04 + ROS2 Humble），已联调跑通 100 Hz 串口桥接 |

> *注*：WSL2 中早期旧目录已备份在 `/home/iceice/projects/Pan_plan_backup_dec03`，勿删勿混用；Windows 侧 `d:\Agent\fzl_project\pan_plan\upstream\ROS2_STUDY` 仅作早期参考，**所有 ROS2 与训练代码改动一律在 WSL2 `/home/iceice/projects/Pan_plan` 中进行并推送到 `TBSJJT/Pan_plan`**。

### 2.2 本机已验证可用的工具链命令
1. **Keil MDK V5.06 无界面编译 STM32 固件（Windows PowerShell）**：
   ```powershell
   cd d:\Agent\fzl_project\pan_plan\upstream\GasRobot_STM32\USER
   $p = Start-Process D:\Keil5\UV4\UV4.exe -ArgumentList '-b','LED.uvprojx','-j0','-o','build_log.txt' -Wait -PassThru
   Get-Content build_log.txt
   ```
2. **MATLAB R2024b（已接入 Antigravity 全局 MCP Server）**：
   * MCP 配置文件：`C:\Users\27995\.gemini\config\mcp_config.json`（调用 `C:\Users\27995\.matlab\agentic-toolkits\bin\matlab-mcp-server.exe`，可直接用 `call_mcp_tool` 调 `evaluate_matlab_code`、`run_matlab_file`、`check_matlab_code`；**切勿执行 `restoredefaultpath`**）。
   * MATLAB 安装路径：`D:\MATLAB2024\Matlab2024bInstall\bin\matlab.exe`。
3. **WSL2 ROS2 Humble 与 PyTorch/ONNX 环境**：
   * WSL2 内核 `6.18.58.1-microsoft-standard-WSL2` 已原生支持 UVC 摄像头驱动（`CONFIG_USB_VIDEO_CLASS=m`）。
   * 系统 Python (`/usr/bin/python3`, `3.10.12`)：用于 `colcon build`、ROS2 节点、`rosbag2_py`、`scipy`、`matplotlib`。
   * 深度学习虚拟环境（`/home/iceice/.venvs/rknn_env/bin/python`, `3.10.12`）：已装好 **`torch 2.4.0+cpu`、`onnx 1.18.0`、`onnxruntime 1.23.2`、`scipy 1.15.3`、`cv2 4.11.0`**。在 WSL2 中跑 `slip_estimator_node` 测试时可加 `export PYTHONPATH="/home/iceice/.venvs/rknn_env/lib/python3.10/site-packages:$PYTHONPATH"`；在 RK3588 上直接 `pip3 install onnxruntime pyserial`。
   * *PowerShell 调 WSL 技巧*：避免在 `wsl -e bash -lc "..."` 中嵌套多层引号，复杂命令建议写临时 `.sh`/`.py` 到 scratch 目录再通过 `wsl -e bash /mnt/c/.../script.sh` 执行。

---

## 3. 硬件配置、协议 v2 字节规范与实车最新进展

### 3.1 硬件关键参数与 STM32 外设映射
* **底盘与电机**：`20×30 cm` 双层亚克力四驱底盘 + `JGB37-520R30-12` 直流减速电机 ×4（`12V`, `1:30` 减速比, 13 线双相霍尔编码器，`TIM` `TI12` 四倍频后 **`1560 PPR`**）+ `TB6612FNG` 驱动（`TIM8` PWM `ARR=7199`）。
* **轮胎**：`100 mm 外径 × 35 mm 宽` Mud Country 软橡胶越野胎（海绵内胎，12 mm 六角轮毂 + 6 mm D 轴联轴器）。
* **四轮定时器与极性映射**（前进方向在协议 v2 `enc_cum[4]` 中已全部统一为正！）：
  * `LF`（左前，`MOTOR_A`）：`TIM5`（原始前进计数为负，`usart3.c` 上传前取反为正）
  * `RF`（右前，`MOTOR_B`）：`TIM4`（`control.c` 读数取反后为负，`usart3.c` 上传前再取反为正）
  * `LB`（左后，`MOTOR_C`）：`TIM3`（前进为正）
  * `RB`（右后，`MOTOR_D`）：`TIM2`（前进为正）
* **板载 IMU**：`ICM20602`（软件 SPI：`PD0=SCK, PD1=MOSI, PD3=MISO, PD4=CS`；量程 `±8g -> 4096 LSB/g`，`±250 dps -> 131 LSB/dps`，41 Hz 硬件低通；底盘右手系：X 前、Y 左、Z 上，逆时针左转 `yaw` 增大）。
* **串口分配**：
  * `USART1` (`PA9/PA10`, `9600 bps`)：蓝牙遥控模块。
  * `USART3` (`PD8/PD9`, **`230400 bps`**, 8N1)：经 CH340 接 RK3588 `/dev/ttyUSB0`。
* **PC 端室内真值相机**：`DCXW100`（OV9732，`1280×720 @ 30fps` MJPG，手动定焦）+ `2.1 m` 俯拍横臂支架 + 车顶 `10×10 cm` 哑光纸 `tag36h11`（ID=0）。

### 3.2 串口协议 v2 精确字节定义（Little-Endian + CRC-16/MODBUS）
> `CRC-16/MODBUS`：多项式 `0xA001`（反射 `0x8005`），初值 `0xFFFF`，低字节在前。实现见 STM32 `HARDWARE/USART3/usart3.c` 与 ROS2 `src/delivery_base/delivery_base/protocol.py`。

#### (1) 上行遥测帧（STM32 $\to$ RK3588，100 Hz，固定 54 字节）
| 字节偏移 | 字段 | 类型 | 物理含义与单位 |
| :--- | :--- | :--- | :--- |
| `0..1` | `head` | `uint8[2]` | `0xAA 0x55` |
| `2` | `type` | `uint8` | `0x01` (`V2_TYPE_TELEMETRY`) |
| `3` | `len` | `uint8` | `48` (`0x30`) |
| `4..5` | `seq` | `uint16` | 递增帧序号（检测丢帧 `seq_gaps`） |
| `6..9` | `t_ms` | `uint32` | STM32 `system_time_ms` 硬件时钟（用于 `Stm32ClockSync` 消除 USB 串口抖动） |
| `10..25` | `enc_cum[4]` | `int32[4]` | `[LF, RF, LB, RB]` 四轮**累计**编码器脉冲（前进均 `>0`，上位机做 3 帧 30 ms 滑动差分测速） |
| `26..33` | `target_x100[4]` | `int16[4]` | 四轮速度环目标 `count/5ms × 100`（前进 `>0`，发布在 `/wheel_states.effort` 供检查 PI 跟踪） |
| `34..39` | `acc_raw[3]` | `int16[3]` | 底盘系加速度 `[ax, ay, az]`（`4096 LSB/g`） |
| `40..45` | `gyro_raw[3]` | `int16[3]` | 零偏卡尔曼校正后角速度 `[gx, gy, gz]`（`131 LSB/dps`） |
| `46..47` | `yaw_cdeg` | `int16` | Mahony 航向角（`0.01°`，`-18000 ~ +18000`） |
| `48..49` | `vbat_mv` | `uint16` | 3S 电池电压 `mV` |
| `50..51` | `status_flags` | `uint16` | `bit0`: IMU 校准成功；`bit1`: 静止 ZARU；`bit2`: 指令激活；`bit3`: 轮速模式 |
| `52..53` | `crc16` | `uint16` | `0..51` 字节的 `CRC-16/MODBUS` |

#### (2) 下行控制帧（RK3588 $\to$ STM32，50 Hz，固定 12 字节，300 ms 超时自动停车）
* **Twist 模式 (`0x10`，对应 `/cmd_vel`)**：`AA 55 10 06 | seq(u16) | vx_mmps(i16) | wz_mradps(i16, 左转为正) | crc16(u16)`
* **左右轮速模式 (`0x11`，对应 `/cmd_wheel_speeds`)**：`AA 55 11 06 | seq(u16) | vl_mmps(i16) | vr_mmps(i16) | crc16(u16)`

### 3.3 截至 2026-12-11 的实车硬件验证状态
* **已烧录并上机实测通过**：
  1. STM32F407 已烧录新固件，RK3588 (`iceice@picopc:/userdata/iceice/Pan_plan`) 已拉取编译 `Pan_plan` 并运行 `ros2 launch delivery_bringup hardware.launch.py serial_port:=/dev/ttyUSB0 enable_lidar:=false`。
  2. **通信稳定性实测**：连续接收 `11,680+` 帧 **`crc_err=0, gaps=0`**；`ros2 topic hz` 实测 `/odom` **99.991 Hz**、`/wheel_states` **99.986 Hz**、`/imu/data_raw` **99.982 Hz**。
  3. **电机与传感器极性实测**：架空下发前进、原地左转、`0x11` 左右轮速指令，**四轮转向与编码器正负号全部正确**；手动逆时针旋转车体 90°，IMU `yaw` **正确增大至 `+90°`**（`imu_z_sign: 1.0` 无需翻转）。
* **当前物理进度**：**100 mm 橡胶胎机械底盘仍在最终组装收尾阶段**，尚未落地做尺量、称重和推车标定。

---

## 4. 软件模块清单与当前诚实技术边界（重要！）

### 4.1 已完成的模块及所在位置（WSL2 `~/projects/Pan_plan`）
1. **`src/delivery_base`**：协议 v2 桥接节点 `stm32_bridge`。同时维护 `/odom/raw`（无补偿基线）和 `/odom`（当收到未超时的 `/slip_est` 且 `use_slip_compensation_in_odom: true` 时自动按 $v_{R,L}(1-s_{r,l})$ 与 $v_x \tan\beta$ 修正），13/13 单元测试通过。
2. **`src/delivery_description` & `src/delivery_bringup`**：URDF 已更新为 `radius=0.05, length=0.035`、`base_footprint_joint z=0.07`；启动文件默认波特率已改为 `230400`。
3. **`src/gt_vision`**：PC 端俯拍真值包。含 `usb_cam_dcxw100.yaml`（强制 MJPG 720P@30fps、关自动曝光、50Hz 防闪烁）、`apriltag_36h11.yaml`（`0.10 m`）、不规则时间戳 Savitzky-Golay 平滑微分节点 `gt_velocity_node`（发布 `/gt/pose`, `/gt/twist`, `/gt/odom` 及 `/gt/reset_origin` 服务）和棋盘格标定工具 `calibrate_checkerboard`。
4. **`training/`**：
   * `extract_bag_to_csv.py`：支持单包/双包读取，利用车端 IMU $\omega_z$ 与俯拍真值 $\omega_{z,\text{gt}}$ 做**重叠归一化互相关**自动消除毫秒级时钟偏差，统一重采样 50 Hz 计算真值 $(s_r, s_l, \beta)$。
   * `features.py`：Froude 特征速度 $v_0 = \sqrt{g \cdot 2b}$ 无量纲化 10 维轮速+IMU 物理残差特征（含前后轮差、$(\dot{v}_w - a_{\text{imu},x})/g$、$(\omega_w - \omega_{\text{imu},z})/\omega_0$）与**左右镜像物理对称增强**。
   * `models.py` & `train_and_export.py`：实现 Korayem NARX 基线（20 隐含层 `tanh`, $d_u=d_y=3$, Scheduled Sampling 训练 + Parallel 闭环评估）与 1 层轻量级 GRU（`hidden=32`），带滑移幅值加权损失 $w(s)=1+3|s|$，一键导出 FP32 `.onnx` + `scaler.json`。
   * `eval_closed_loop_bag.py` & `few_shot_finetune.py`：Phase 4 A/B 闭环轨迹误差统计出图与 Phase 5 室外小样本微调。
5. **`src/slip_estimator` & `src/asmc_controller`**：
   * `slip_estimator_node`（50 Hz）：ONNX Runtime CPU 推理，发布 `/slip_est` 和 `/slip_est/latency_ms`，带低速静止防漂移锁零。
   * `asmc_controller_node`（50 Hz）：反步法 + 速度级 PI 滑模面 ASMC，支持 `circle` / `figure8` / `nav2_plan` 三种轨迹源与 `enable_slip_comp` 一键对比开关，输出 `/cmd_wheel_speeds`。已在 WSL2 虚拟串口闭环联调通过。

### 4.2 接手 Agent 必须清楚的 3 项未完成/占位事实
1. **物理几何与底层参数仍是占位值（待底盘装完落地实测替换）**：
   * 有效轮半径 `0.050 m`、轮距 `0.266 m`、轴距 `0.206 m`、滑移转向等效轮距系数 `skid_steer_chi = 1.00`（四驱橡胶胎真实 $\chi$ 通常在 `1.15~1.50`）、死区前馈 `MOTOR_DEADZONE_PWM = 380`、整车质量 `mb = 2.3 kg` 均为暂定值。
2. **当前仓库中的 `.onnx` 模型权重是合成数据干跑（Dry-Run）占位权重**：
   * `src/slip_estimator/models/{gru_imu_slip.onnx, narx_baseline.onnx, scaler.json}` 是用 `generate_synth_dataset.py` 跑通软件流水线生成的**占位模型**，**严禁直接当作实车最终权重或写入论文实验数据**；必须用实车采集的真实 `ros2 bag` 重训覆盖。
3. **Phase 2 仿真的定位与后续回灌要求**：
   * `d:\Agent\fzl_project\pan_plan\sim_matlab\sim_torque_asmc.m` 是复刻 Korayem (2024) 的力矩级理论仿真（含改进 Dugoff 轮胎模型，用于论文理论章节证明 ASMC 消抖振与滑移补偿有效性）。
   * `sim_velocity_asmc.m` 目前采用的是“真值滑移 + AR(1) 有色误差”和理想航向加噪，仅用于前期验证“速度环控制架构的误差容忍度”，**并未在仿真闭环内真实跑陀螺仪零偏积分和编码器+IMU 盲估计器**。待实车辨识出真实电机时间常数 `tau_m`、IMU 噪声特性并采回真实滑移数据训出 `.onnx` 后，可按需用实测参数更新仿真数字孪生。

---

## 5. 下一步分阶段执行计划（接手 Agent 操作 SOP）

### Step 1：底盘组装落地后的 10 分钟物理标定与参数回填
当用户告知“底盘装好了”，引导用户实测以下 4 组数据并同步更新对应文件：
1. **尺量新轮距 $2b$、新轴距 $L$、称满载总重 $m$**。
2. **平推直行 `2.000 m`**，记录起终点 `ros2 topic echo /wheel_states --once` 四轮 `position` 平均增量 $\Delta\bar{\theta}$，计算真实有效滚动半径 $R_{\text{eff}} = 2.000 / \Delta\bar{\theta}$。
3. **干地原地慢转 `360°`（$2\pi\text{ rad}$）**，由左右轮弧长差 $\Delta s = R_{\text{eff}}(|\Delta\theta_R| + |\Delta\theta_L|)/2$ 计算等效轮距 $2b_{\text{eff}} = \Delta s / \pi$ 及系数 $\chi = (2b_{\text{eff}}) / (2b)$。
4. **干地阶跃测试**（下发 `vx = 0.15 m/s` 和 `0.30 m/s` 录 5 秒 `/wheel_states`）：检查低速起步是否平顺，辨识真实一阶时间常数 `tau_m`。
* **拿到数据后必须同步回填的 5 个位置**：
  1. STM32 `HARDWARE/CONTROL/control.h`：`WHEEL_EFFECTIVE_RADIUS_M`、`MOTOR_DEADZONE_PWM`
  2. STM32 `HARDWARE/MOTOR/motor.h`：`SKID_HALF_TRACK_M`、`SKID_HALF_WHEELBASE_M`、`SKID_STEER_CHI`（改完重编 `LED.hex` 提醒用户重刷一次，并在 RK3588 `git pull`）
  3. ROS2 `src/delivery_base/config/stm32_bridge.yaml`：`wheel_radius_m`、`track_width_m`、`wheelbase_m`、`skid_steer_chi`
  4. ROS2 `src/slip_estimator/config/slip_estimator_indoor.yaml` & `src/asmc_controller/config/asmc_indoor.yaml`：同上几何参数
  5. ROS2 `src/delivery_description/urdf/delivery_robot/` & `src/delivery_navigation/config/nav2_params.yaml`：轮距、轴距与机器人外轮廓 `footprint`

### Step 2：PC 端（WSL2）DCXW100 俯拍相机与 AprilTag 真值链路联调
详细命令见 `docs/phase3_data_capture_guide.md`：
1. 在 WSL2 安装二进制包：`sudo apt install -y ros-humble-usb-cam ros-humble-apriltag-ros ros-humble-camera-calibration`。
2. 在 Windows 管理员 PowerShell 用 `usbipd bind` + `usbipd attach --wsl` 将 DCXW100 直通进 WSL2 `/dev/video0`，用 `v4l2-ctl --list-formats-ext` 确认 `MJPG 1280x720 @ 30fps`。
3. 架上 `2.1 m` 横臂支架（底座压水瓶配重），手动拧清对焦后用胶水锁死镜头，运行 `ros2 run gt_vision calibrate_checkerboard` 生成真实内参覆盖 `src/gt_vision/config/camera_info_dcxw100.yaml`。
4. 车顶平贴 `10×10 cm` 哑光纸 `tag36h11`（ID=0，实测黑框边长核对 `apriltag_36h11.yaml` 的 `size`），启动 `ros2 launch gt_vision gt_overhead.launch.py`，确认 `/gt/pose` 和 `/gt/twist` 稳定 30 Hz 无跳变。
5. 配置 PC (WSL2) 与 RK3588 局域网互通（Win11 `.wslconfig` 设 `networkingMode=mirrored` + 同一 `ROS_DOMAIN_ID` + `chrony` 对时；若分机录包亦支持离线互相关对齐）。

### Step 3：室内多工况真实滑移数据采集与离线打标
1. 按 5 类工况采集 `ros2 bag`（每组 40~60 s，可用蓝牙 `M:BT` 手驾或脚本发变速圆/8字指令）：
   * 干地面基线（0~8% 低滑移）
   * 肥皂水/塑料膜湿滑地面（15~45% 中滑移）
   * `2.0~2.5 cm` 薄沙槽 + 拖轻量沙袋雪橇（35~75% 高滑移，注意 100 mm 胎离地约 3.2 cm，沙层勿超 3 cm 防托底）
   * 左右对开路面（左干右湿，构造强不对称打滑与横摆残差）
   * 急加减速与急转弯
2. 运行 `training/extract_bag_to_csv.py` 将所有真实 bag 转为 `training/data_real/train/*.csv` 与 `training/data_real/test_indoor/*.csv`（务必抽查互相关对时偏移量 `lag` 和滑移率曲线分布是否合理）。

### Step 4：实车数据训练、消融实验与端侧模型更新
1. 在 WSL2 用 `~/.venvs/rknn_env/bin/python` 运行 `training/train_and_export.py --data-dir data_real --out-dir artifacts_real --epochs 150`。
2. 在真实测试集上输出论文第 3 章核心消融表：
   * **Korayem NARX 基线（仅轮速）** vs **无量纲 IMU 残差 GRU**；
   * **普通 MSE** vs **滑移幅值加权损失 + 左右镜像增强**（重点对比 `|s| >= 0.30` 高滑移区间 RMSE）。
3. 将训好的真实 `gru_imu_slip.onnx`、`narx_baseline.onnx`、`scaler.json` 复制覆盖到 `src/slip_estimator/models/`，推送 GitHub 并在 RK3588 `git pull`。

### Step 5：RK3588 室内抗滑闭环 A/B 实测与论文出图
1. 在相同湿滑/薄沙场地上，固定起点分别运行：
   * **无补偿组**：`ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=false`（及 `figure8`）
   * **抗滑补偿组**：`ros2 launch asmc_controller antislip_closed_loop.launch.py path_source:=circle enable_slip_comp:=true`（及 `figure8`）
   * *可选加分实验*：开启激光雷达地图与 Nav2，测试 `path_source:=nav2_plan` 点选目标抗滑跟踪。
2. 同步录下 `/gt/pose`、`/odom`、`/odom/raw`、`/slip_est`、`/slip_est/latency_ms`、`/asmc/reference_pose`、`/cmd_wheel_speeds`。
3. 运行 `training/eval_closed_loop_bag.py` 自动统计真实地面轨迹 RMSE、最大误差、IAE、里程计漂移抑制率与 RK3588 单帧 ONNX 推理耗时分布，生成论文第 4 章实车闭环核心对比图。

### Step 6：室外较大底盘跨尺度迁移验证（拓展阶段）
1. 实测室外大车轮径与轮距，填入 `slip_estimator_outdoor.yaml` 与 `asmc_outdoor.yaml`，接入 RTK-GNSS 位姿/速度话题。
2. 先跑 `env:=outdoor` **零样本（Zero-shot）** 滑移估计与抗滑闭环；再采集 3~5 分钟室外数据运行 `training/few_shot_finetune.py` 做小样本微调对比，完成论文第 5 章跨尺度泛化验证。
