# P0 复核与 P1 软件验证｜2026-12-12

基线为 WSL2 /home/iceice/projects/Pan_plan，HEAD 1ef7496 加本次开始时的未提交修改。保留此前用户注释，已解决的两处错误提示更新为现行行为。未修改 STM32、MATLAB、原有 data_synth 或部署权重，未推送和上车。

## 两个缺陷

1. 已在临时目录复现旧生成器 TypeError。现在 moving 为独立的车体运动标志，valid_r、valid_l、valid_beta 分列，保存半径、轮距、标签版本与 is_synthetic。制动侧生成模型与反算增益一致。真实模式拒绝新合成数据及缺 v2 字段的旧数据。16 个新 CSV 均写入 build/p1-check/synth。
2. 原微调导出后室外清单不存在，旧文件的 GRU 哈希不符且轮距为 0.266 m。现用单独的室外目录，复用室内标准化统计，写出当前标签版本、采样时间、来源、室外几何、父检查点和新 GRU 文件哈希。室内 NARX 哈希不会被当作室外模型使用。缺失或错误的检查点不再静默改用随机初始化。输入室内 scaler.json 不会被覆盖。

### 复查示例

从 WSL 仓库根目录执行。下列使用已生成的干跑数据与独立输出目录，仅验证接口，不能用于实车或模型排名。

```bash
D="$PWD/build/p1-check"
PY="$HOME/.venvs/rknn_env/bin/python"
export OMP_NUM_THREADS=1
"$PY" training/generate_synth_dataset.py --out-dir "$D/synth"
"$PY" training/train_and_export.py --data-dir "$D/synth" --out-dir "$D/pre2" --epochs 1
"$PY" training/few_shot_finetune.py --indoor-ckpt "$D/pre2/gru_indoor_pretrained.pt" --scaler "$D/pre2/scaler.json" --outdoor-dir "$D/synth/test_outdoor_zeroshot" --out-onnx "$D/out/gru.onnx" --outdoor-track-width 0.65 --outdoor-wheel-radius 0.14 --outdoor-chi 1.1 --epochs 1
```

正式使用时室内训练和室外微调两次都要显式声明 --data-source real，使用真实 v2 数据与实测几何。旧室内清单若缺 checkpoint_sha256，须用新版重新导出受校验的室内模型。室外微调与零样本测试须分不同试次。以上干跑重复使用了同一室外文件，仅测接口。启动选择 model_type:=gru，model_path、scaler_path 分别指向新导出文件和同目录 scaler.json，bridge_config、估计器和控制器的轮径、轮距、χ 三处一致。大车模板数值还没有实测。零样本部署仍需独立、受控的跨车几何适配验证，不能拿室内清单直接启动。

## 力矩仿真与速度实车

实车的两个反馈环分别是编码器 → STM32 200 Hz 轮速 PI → PWM → 电机 → 编码器，以及车端轮速与 IMU → 滑移估计和里程计 → RK3588 50 Hz 跟踪控制 → 左右目标轮速 → 底盘运动 → 车端传感器。独立相机评价实际位置。里程计可能在真实车辆走偏时仍显示较小误差，所以要报告相机真值结果。

- sim_torque_asmc.m 第 131、231、260、285 行一带先给定滑移，再计算轮胎力、力矩和状态。它适合说明原方法与力学机理，无法用预设滑移证明滑移被主动压低。
- sim_velocity_asmc.m 第 116、132、155、169、191 行一带使用真值加噪、旧式 1−s 补偿、给定一阶滞后。它尚未与 P0 分段定义、限幅和真实估计器一致。这两个脚本本轮未改，不宜把已有图标为最终实车控制算法验证。
- 建议将验证衔接到实车接口。先用干地正反向阶跃和转弯测各轮目标到实际轮速的延迟、时间常数、饱和与稳态误差，独立留一组轨迹验证。再在速度级仿真中复用 P0 数学约定、采样周期与限幅，输入车端可测量量。若保留 Dugoff 作为仿真被控对象，应显式加入轮速 PI、执行器限幅、轮速及车体状态演化，让滑移由轮速和地速计算。参数未辨识时只报告敏感性与假设，不声称已验证的实车轮胎力。单独的实车数据回放能测估计误差，不能替代闭环试验。
- 控制理论单列速度级误差分析，考虑估计偏差、内环跟踪误差、采样延迟和饱和。原力矩级证明不直接迁移。最终比较无补偿、仅里程计补偿、完整补偿，固定轨迹周期与限幅，真值跟踪误差和实测滑移分开汇报。若要证明 ASMC 本身的贡献，再加同估计器的普通跟踪控制。这样工作集中在可验证的控制问题上，是否满足毕业要求仍按课题组标准确定。

## 本机验证记录与边界

- 4 个 ROS 2 包构建成功，46 项选定功能测试通过。包括 40 项 P0 检查、合成 CSV、微调导出、正反标定、安装偏置与滤波、已知时差 SQLite bag、投影角点标定求解与 YAML 回读。Torch 导出有 3 条跟踪及批量维度提示，验收限于单步 batch=1，已比较 PyTorch 与 ONNX 输出及隐藏状态。
- 文件级验证使用 dry-run，已实际检查模型哈希与参数，能在普通模式推理，require_real 拒载。通过内存中的独立契约测试验证匹配时通过、几何错误时拒绝。没有生成或部署任何冒充实测的模型。
- 本机项目内解包 usb_cam 0.8.1、image_proc 3.0.9、apriltag_ros 3.4.0 等依赖，不改变系统 ROS 安装。RGB 图像跨节点传输出现严重掉帧，默认采用 MJPG 解码后发送 mono8、独立 image_proc 校正、apriltag_ros 识别、TF 和真值节点。只对本终端使用 Cyclone DDS 回环配置。两次 1280×720 图像注入约 28.51、28.37 Hz，设定位移 0.200 m，均恢复约 0.20001 m。录包脚本另测得到 228 帧位姿和 228 帧速度，平均 28.68 Hz，最大间隔 36.32 ms。用于检查程序和方向，不代表实车分辨率、相机帧率或精度。
- 棋盘格测试使用数学投影的角点，跳过相机和实际角点提取。未接入 DCXW100、未取得真实内参、未实测 R_eff 和 χ、未完成首批实车采集。Windows 目前没有可用 usbipd 命令，WSL 无 /dev/video*。P1 现场清单列出后续实操。
