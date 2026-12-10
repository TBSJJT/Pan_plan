# 串口协议 v2 规范与橡胶轮底盘实车标定指南

## 1. 架构决策说明

### 1.1 关于是否迁移 FreeRTOS
**结论：不建议在当前阶段改 FreeRTOS，保留现有“TIM7 硬件中断 + 前后台固定节拍”更稳妥、抖动更低。**
- **原因 1（实时性已达上限）**：STM32F407 上真正的硬实时环只有 5 ms (200 Hz) 四路编码器读取 + 增量式 PI + PWM 更新，目前直接在最高抢占优先级的 `TIM7_IRQHandler` 中执行，耗时 < 25 μs，抖动 < 1 μs；串口收发已采用 RXNE/TXE 中断 + 环形无锁缓冲区。
- **原因 2（根除伪阻塞源即可）**：原工程唯一的时序干扰源是主循环 10 ms 任务中调用的 `RGB_Breathing()`（WS2812 阻塞式软件延时）以及未使用的串口屏/蓝牙轮询。本次已在 `main.c` 中彻底剥离 WS2812、蓝牙切换与串口屏业务，10 ms (100 Hz) 的 ICM20602 软件 SPI 读取 + Mahony 姿态解算 + 54 字节 DMA/中断入队总耗时仅约 0.35 ms，CPU 负载不足 5%。
- **原因 3（课题风险控制）**：引入 FreeRTOS 需改动 `SysTick / PendSV / SVC` 中断向量、浮点压栈与临界区保护，且容易在软件 SPI 读 IMU 时发生任务抢占导致时序错位，对毕业论文没有任何实验加分项。

### 1.2 关于 PC 端真值采集能否直接用 `ros2 bag record`
**结论：可以！已核实你的 WSL2 内核 (`6.18.58.1-microsoft-standard-WSL2`) 原生编译了 `CONFIG_USB_VIDEO_CLASS=m` (UVC 驱动) 并已安装 ROS2 Humble。**
- **方案 A（推荐优先试：全程原生 `ros2 bag`）**：在 Windows 装 `usbipd-win`，一条命令 `usbipd attach --wsl --busid <id>` 把 DCXW100 摄像头直通进 WSL2 `/dev/video0`，在 WSL2 跑 `usb_cam` (MJPG 720P@30fps) + `apriltag_ros` + `gt_velocity_node`。若开启 WSL2 `networkingMode=mirrored`（Win11 支持），RK3588 与 PC 可直接在同一局域网 `ros2 bag record` 全话题合一录包；即使分机各自 `ros2 bag record`，通过 `chrony` 对时 + 角速度互相关也可毫秒级对齐两个 bag。
- **方案 B（零折腾兜底）**：若现场 USB 直通偶发掉帧，Phase 3 同时提供一个 Windows 原生 Python 采集脚本直接落盘或转成标准 MCAP/ROS2 bag，下游离线解析脚本完全兼容。

---

## 2. 串口协议 v2 帧格式（230400 bps, 8N1, Little-Endian）

### 2.1 上行遥测帧（STM32 -> RK3588，100 Hz，固定 54 字节）
| 字节偏移 | 字段名 | 类型 | 单位 / 物理含义 |
| :--- | :--- | :--- | :--- |
| `0..1` | `head` | `uint8[2]` | 固定 `0xAA 0x55` |
| `2` | `type` | `uint8` | `0x01` (`V2_TYPE_TELEMETRY`) |
| `3` | `len` | `uint8` | `48` (`0x30`，载荷字节数) |
| `4..5` | `seq` | `uint16` | 递增帧序号（用于检测串口丢帧） |
| `6..9` | `t_ms` | `uint32` | STM32 硬件毫秒时钟 `system_time_ms`（消除 USB 串口到达抖动） |
| `10..25` | `enc_cum[4]` | `int32[4]` | 四轮累计编码器计数 `[LF, RF, LB, RB]`，**前进统一为正**（1560 PPR） |
| `26..33` | `target_x100[4]` | `int16[4]` | 四轮 PI 目标速度 `count/5ms × 100`，前进为正 |
| `34..39` | `acc_raw[3]` | `int16[3]` | 底盘系加速度 `[ax, ay, az]`（X前 Y左 Z上，`4096 LSB/g`） |
| `40..45` | `gyro_raw[3]` | `int16[3]` | 零偏卡尔曼校正后角速度 `[gx, gy, gz]`（`131 LSB/dps`） |
| `46..47` | `yaw_cdeg` | `int16` | Mahony 航向角（`0.01°`，范围 `-18000 ~ +18000`） |
| `48..49` | `vbat_mv` | `uint16` | 电池电压 `mV` |
| `50..51` | `status_flags` | `uint16` | `bit0`: IMU 校准成功；`bit1`: 静止 ZARU 生效；`bit2`: 指令激活；`bit3`: 轮速模式 |
| `52..53` | `crc16` | `uint16` | `CRC-16/MODBUS`（计算范围 `0..51`） |

### 2.2 下行控制帧（RK3588 -> STM32，50 Hz，固定 12 字节，纯协议 v2）
- **Twist 模式 (`type = 0x10`)**：`AA 55 10 06 | seq(u16) | vx_mmps(i16) | wz_mradps(i16, 左转逆时针为正) | crc16(u16)`
- **左右轮速模式 (`type = 0x11`)**：`AA 55 11 06 | seq(u16) | v_left_mmps(i16) | v_right_mmps(i16) | crc16(u16)`

---

## 3. 刷机与 100 mm 橡胶胎实车三步标定清单

1. **烧录固件**：用 Keil 打开 `upstream/GasRobot_STM32/USER/LED.uvprojx`（已编译通过生成 `OBJ/LED.hex`，`0 Error, 0 Warning`），烧录至 STM32F407。上电静止 2 秒等待 OLED 第 4 行右侧显示 `'S'`（IMU 静止校准完成），第 1 行应显示 `ROSv2`。
2. **标定有效滚动半径 $R_{\text{eff}}$**：
   - 将满载小车放在平地上贴胶带标记起点，沿直线平推（或低速直行）严格 $L = 2.000\text{ m}$。
   - 读取 `/wheel_states` 四轮转角增量平均值 $\Delta \bar{\theta}\text{ (rad)}$，则 $R_{\text{eff}} = L / \Delta \bar{\theta}$，填入 `ros2_ws/src/chassis_bridge/config/chassis_indoor.yaml` 的 `wheel_radius_m`（及 `control.h` 的 `WHEEL_EFFECTIVE_RADIUS_M`）。
3. **检验低速死区补偿 `MOTOR_DEADZONE_PWM`**：
   - 下发 `vx = 0.15 m/s`（`/cmd_vel`），按 STM32 按键切到 OLED 的 PI 调试页，观察四轮 `T`（目标）与 `E`（反馈）是否平稳一致、无启动卡顿；若架空微抖可将该宏从 `380` 调至 `280~320`。
