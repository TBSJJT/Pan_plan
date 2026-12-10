# Phase 1 仓库审计报告

> 审计对象：`upstream/GasRobot_STM32`（Keil 工程 `USER/LED.uvprojx`）与 `upstream/ROS2_STUDY`（`delivery_base` 串口桥接）。审计时间：2026-12-10。

## 1. STM32 现状

### 1.1 调度结构
| 任务 | 周期 | 位置 | 内容 |
| :--- | :--- | :--- | :--- |
| 电机闭环 | 5 ms（200 Hz） | TIM7 中断 `Data_collection()` | 读四路编码器增量 → 取 ROS 指令 → `Drive_Motor()` 麦轮逆解 → 增量式 PI → PWM |
| IMU | 10 ms（100 Hz） | 主循环 | 软件 SPI 读 ICM20602（±8 g / 4096 LSB/g，±250 dps / 131 LSB/dps）→ 零偏卡尔曼 → Mahony 姿态 |
| 遥测上传 | 20 ms（50 Hz） | 主循环 | `Data_transition()` 打包 → USART3 TXE 中断发送 |
| 电池/OLED | 100 ms | 主循环 | — |

### 1.2 编码器与几何参数
- TIM5/TIM4/TIM3/TIM2 编码器模式 `TI12`（4 倍频），输入滤波 0x0F。
- 映射：A=TIM5（左前）、B=TIM4 取反（右前）、C=TIM3 取反（左后）、D=TIM2（右后）。
- `ENCODER_COUNTS_PER_METER = 12417/2 ≈ 6208.5 count/m`，反推轮径：1560 / (π × 6208.5) ≈ **80 mm**，与 ROS 仿真 `wheel_radius: 0.04` 一致。
- `motor.h`：`MEC_wheelspacing = 0.133`（半轮距，轮距 0.266 m），`MEC_axlespacing = 0.103`（半轴距，轴距 0.206 m）。
- 运动学为**麦克纳姆轮**逆/正解（旋转半径 a+b = 0.236 m），另有 VX/VY/VZ 标定系数。

### 1.3 速度环
- 增量式 PI：`Kp=90, Ki=40`，偏差乘 0.5 适配 4 倍频；`|Target|<0.01` 时清零输出。
- **没有死区启动补偿**。

### 1.4 串口协议（USART3，PD8/PD9，115200，经 CH340 接 RK3588 `/dev/ttyUSB0`）
- 下行 9 B：`7B | vx i16 | vy i16 | wz i16 | sum | 7D`（mm/s、mrad/s，大端；限幅 500 mm/s、1.2 rad/s；300 ms 超时停车）。
- 上行 23 B @50 Hz：`7B | vx vy wz | acc xyz | gyro xyz | yaw | sum | 7D`。

**与课题需求的差距：**
1. 上行只有麦轮正解后的合成速度，**没有四轮独立轮速**。
2. 合成速度只取最近一个 5 ms 窗口的编码器增量：0.2 m/s 时每 5 ms 约 6 个计数，量化误差约 16%，并且 20 ms 内其余 15 ms 的数据被丢掉（混叠）。
3. 没有 STM32 时间戳和帧序号，丢帧无法发现，时间对齐只能靠串口到达时刻。
4. 校验只是 8 位累加和。
5. 上传频率 50 Hz，低于文档要求的 100 Hz。

### 1.5 可复用 / 需剥离
| 类别 | 模块 |
| :--- | :--- |
| **直接复用** | `ENC`、`MOTOR`（TB6612 + TIM8 PWM）、`TIMER7`、`ICM20602`、`SOFTWARE/IMU`（零偏卡尔曼 + Mahony）、`USART3` 环形缓冲收发框架、`WATCHDOG`、`ADC`（电池电压）、`SYSTEM` |
| **需改造** | `CONTROL`（麦轮运动学 → 差速/滑移转向；增加死区补偿）、`USART3` 协议（扩充 v2 帧） |
| **剥离/禁用（APP 层）** | `USART_HMI`、`USART1_Bluetooth` 蓝牙模式、`UART4-NRF`、`ws2812`（主循环 10 ms 任务里仍在调用 `RGB_Breathing`，可能阻塞 IMU 时序）、`DataScope_DP`、KEY 切换控制模式（误触会切到蓝牙模式） |
| **未参与编译（忽略）** | `CSB`、`GY25`、`MLX90614`、`MPU9250`、`dmp`、`STEER`、`REMOTE`、`SENSOR`、`Motor_Con`、`DRIVER/DRIVER2`、`TIMER2_CSB/4/5` 等 |

## 2. ROS2 现状（`delivery_base`）
- 结构清晰：`protocol` / `serial_transport` / `imu` / `odometry` / `parameters` 分层，带单元测试，**可整体作为 `chassis_bridge` 的基础**。
- 当前发布 `/odom`、`/imu/data_raw`、TF；里程计是麦轮 (vx, vy) 积分，yaw 直接用 STM32 积分值。
- 需要补齐：v2 协议解析；`/wheel_states`（建议直接用 `sensor_msgs/JointState`：position = 累计转角 rad，velocity = rad/s，不需要自定义消息）；`/imu/data` 带标准时间戳（STM32 ms 时间戳映射到 ROS 时间）；差速/滑移转向里程计。
- `delivery_mapping/navigation/planner/simulation/tasks`、`lslidar` 驱动、Gazebo 描述等与本课题无关，不使用。

## 3. 协议 v2 草案（待确认后实现）
上行 @100 Hz（STM32 10 ms 任务，与 IMU 同拍采样）：

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| 帧头 | u8 ×2 | `0xAA 0x55`（与旧帧 `0x7B` 区分） |
| 类型 / 长度 | u8 ×2 | 便于以后扩展 |
| seq | u16 | 帧序号，检测丢帧 |
| t_ms | u32 | STM32 `system_time_ms` |
| enc_cum[4] | i32 ×4 | 四轮**累计**编码器计数（LF, RF, LB, RB），上位机任意窗口差分 |
| tgt[4] | i16 ×4 | 四轮目标速度（便于分析速度环跟踪） |
| acc[3] / gyro[3] | i16 ×6 | 原始加速度、零偏校正后角速度 |
| yaw | i16 | 0.01° |
| vbat | u16 | mV |
| CRC16 | u16 | CRC-16/MODBUS |

约 54 B × 100 Hz ≈ 5.4 KB/s，115200 波特率下占用约 47%；建议提高到 230400（CH340 支持）。下行保留旧 9 B 速度帧，另加一种“左右侧目标轮速”帧给 ASMC 用。
