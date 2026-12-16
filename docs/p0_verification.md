# Pan_plan P0 变更、验证和使用说明

2026-12-11 · WSL2 /home/iceice/projects/Pan_plan · 基线 1ef7496 · 未提交，未推送，未上车。

## 已验证范围

- ROS 2 Humble 构建 delivery_base、gt_vision、slip_estimator、asmc_controller 成功。40 项功能检查通过，含原有 18 项。没有运行整个导航栈或全仓格式测试。
- 新增的 SQLite ROS 2 bag 测试使用已知轨迹构造消息，经过真实 rosbag2 写入、读取、CSV 提取、单包与双包评分、JSON/PNG 导出。用 3 s、0.1 m/s 的速度差验证 IAE 为 0.45 m·s，里程计 RMSE 降幅测试值为 90%。这些是预设的回归算例。
- 已有合成 CSV 的单轮训练验证了两条路径。仅室内训练、验证、测试集使用 du=5、dy=3、关闭加权和镜像。全数据路径使用 du=dy=3、打开加权和镜像。均完成导出。PyTorch 和 ONNX 单步最大绝对差小于 2.4×10⁻⁷。没有替换打包的占位权重。
- 在本机 Cyclone DDS、隔离域和新建 PTY 上启动实际桥接与控制节点。验证默认零速、显式使能后输出、遥测中断后零速、恢复后锁定、干净退出。三次从停止发送到观察到零速串口帧分别为 115.0、118.0、115.2 ms。配置阈值 120 ms，从上次有效采样起算，受测试相位及周期影响。没有测量机械制动距离。单项断流和无效值另由回调测试验证。
- 同一 WSL 环境的默认 Fast DDS 能发现服务，但未收到使能应答。更换域、延长等待和指定 UDP 回环后仍未解决。测试脚本仅在自身进程及子进程默认选用 Cyclone DDS，不修改系统配置。车端需独立复核中间件、通信和停车。硬件物理急停不可由软件看门狗替代。
- 已实测旧占位模型和大车/小车几何参数不一致两种启动均在打开串口之前被拒绝。

## 数学约定与适用范围

纵向滑移按车轮运动方向定义。令 w 为带符号的轮缘速度，g 为该侧实际地速，g_R/L = vx ± B·wz/2，B 为实体轮距。有效时 s=(|w|−|g|)/max(|w|,|g|)。牵引为正，制动为负，前进和倒车一致。地速还原 g=w·G，牵引时 G=1−s，制动时 G=1/(1+s)。完全空转为 +1。|w|<0.05 m/s 或轮地反向时该轮标签无效，保留原始速度。侧偏角按 atan(vy/vx) 定义，仅在 |vx|≥0.05 m/s 且 |β|≤0.55 rad 时参与训练。三个通道单独掩码。

在线限制制动侧增益最高为 2，逆补偿放大最多 4 倍，过零或换向不提升指令。控制器仍执行轮速限幅。这些是保守的初始设置，有效域内的数学反算与限幅后的控制行为需要区分。每侧地速已经包含转向损失，补偿状态用实体轮距，原始基线用 χB。χ 仍参与轮速与 IMU 残差特征。当前物理尺寸、χ 和控制限值尚未落地标定。

## 运行变化

1. 仅采集数据时沿用硬件桥接。闭环专用 launch 隔离 /cmd_vel，只使用轮速输出。保留原硬件启动链路。勿同时启动两个串口桥。Nav2 路径须能转换到 odom 且在 2 s 内刷新，尚未进行导航实测。
2. 专用 launch 默认关闭补偿、等待显式使能。A 组保持默认。B 组只设置 enable_odom_comp:=true。C 组设置 enable_slip_comp:=true，里程计跟随打开。run_estimator:=true 可仅记录。B/C 和记录预测均需实车模型，model_type 默认为 narx，也可选择 gru。模型权重和 scaler.json 必须匹配，支持 model_path 和 scaler_path。桥接、估计器与控制器几何须一致，室外须额外指定匹配的 bridge_config。
3. /asmc/enable 使用 std_srvs/srv/SetBool。false 表示停止，true 仅在有效反馈完整时允许起步。关键输入或控制调度超时后清积分并保持停机，须重新使能。轨迹完成后也会解除使能。停止指令与现场独立急停均需架空复核。
4. 正式部署前重新提取 v2 标签，使用实测轮径和轮距，按完整试次放入 train、可选 val、test_indoor、可选 test_outdoor_zeroshot。训练端需同步传入 --wheel-radius、--track-width、--skid-chi。默认 --data-source dry-run。仅对核实过的实车采集数据使用 --data-source real。模型来源属操作人声明，哈希校验只检查模型与元数据是否配套。弱激励无法可靠对时，只有在已验证同步后才可用 --no-xcorr。长缺口需分段。
5. 评估脚本支持 --nocomp-gt-bag 与 --comp-gt-bag，另包必须指定相应 --nocomp-gt-offset 或 --comp-gt-offset，单位秒，从相机时间戳中减去。每组都需有起止真值，覆盖率至少 95%，两组时长和参考轨迹须匹配。评分按起点刚体对齐，输出同名 JSON 与 PNG。没有足够真值、里程计或延迟样本时不能宣称相应改善。两组同样提前中断仍需人工核对预期时长。

## 复查命令

在 WSL2 仓库根目录运行。以下只会连接测试程序生成的虚拟串口。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select delivery_base gt_vision slip_estimator asmc_controller
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=168 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONPATH="$HOME/.venvs/rknn_env/lib/python3.10/site-packages:$PYTHONPATH"
python3 -m pytest -q src/delivery_base/test/test_{imu,odometry,parameters,protocol,serial_transport}.py src/{gt_vision/test/test_smoother,asmc_controller/test/test_controller,asmc_controller/test/test_interlock,slip_estimator/test/test_inference}.py training/test_p0.py
python3 training/check_p0_serial.py
```

## NARX 与 GRU 的取舍

| 本机 WSL CPU 单线程 | NARX 3/3 | GRU 32 |
|---|---:|---:|
| 文件大小 | 2,550 B | 18,527 B |
| ONNX 单步均值，2,000 次，重新导出的干跑模型 | 6.35 μs | 14.36 μs |
| 推理引擎 step 中位数，打包模型 | 29.09 μs | 32.61 μs |
| 推理引擎 step P95，打包模型 | 45.86 μs | 59.45 μs |

引擎计时预热 500 步，记录 10,000 步，含特征、历史、推理和后处理，不含 ROS 调度、串口及执行器。纯模型和引擎是分开测量的两次运行。以上均非 RK3588 数据。

50 Hz 下 du=3 使用当前及前两次输入，跨度 40 ms，轮速差分额外引用上一次原始值。dy=3 使用 20、40、60 ms 前的预测输出，递归反馈可传递更早信息。0.05–0.30 s 对应 2.5–15 个采样间隔。建议先以 NARX 3/3 为起点，冻结完整测试试次，按同一验证集依次试 3/3、5/3、10/3、16/3，按需再改变 dy。用 --du、--dy、--seed、--no-weighted、--no-mirror 控制配置，各次使用独立 --out-dir。先按验证集选阶，最终测试集只用于最终报告。现有训练脚本每次均计算测试指标，选阶期间应把独立最终试次放在工作目录之外。

现有两种网络的输入不同。若要分辨结构优势，应让两者使用相同传感器和特征再比较。持续匀速共同打滑时轮速与 IMU 可能无法确定绝对地速，增加历史长度也不保证可辨识。先评估不同地面、制动、过零、持续空转与转向，再决定是否保留 GRU。
