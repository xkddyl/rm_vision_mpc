# Yaw 同帧诊断与离线重放

本阶段保持 LOS 参考、MPC 权重、限制、A6/5A 字节格式和下位机控制不变。新增的是观察与重放接口；没有修复规划器跨消息连续性，也没有烧录或使能电机。

## 一帧究竟记录什么

```mermaid
flowchart LR
  T[同一条 Target 输入与时间戳] --> R[100 点参考窗口与候选序号]
  R --> P[原 MpcPlanner 求解]
  P --> C[原时效检查与 A6 封包]
  C --> U[USB 写入完成]
  U --> J[mpc_frame 原子记录]
  F[最近一次通过解析的 5A 姿态] --> J
  J --> D[JSONL / CSV / PlotJuggler]
  J --> O[PC 离线执行相同 C++ 链路]
```

`/serial_driver/mpc_frame` 是可选 `std_msgs/String` JSON，`schema=1`。同一记录含 run_id、64 位 frame_id、A6 序号、输入、实际参数、全部参考窗口、候选序号、原始 double 规划结果、最终 A6 字段和 38 字节 HEX。仅在 USB 写入返回后发布，失败写入不生成成功记录。

最新 5A 缓存在接收线程写入，在规划入口通过短互斥锁复制。它与本帧记录绑定，但不是与相机同时采样的硬件反馈。`transport_age_ms` 是主机收到反馈后的时间；没有电机真实角速度、MCU IMU 采样时刻、遥控档位或 MCU ACK。这些字段明确标记 unavailable。`valid_at_send` 只是历史发送有效标志，不代表当前 MCU 仍在执行。

记录只观察，不限幅、不滤波、不触发模式、不给串口增加命令。发布在控制写入之后；存在额外计算/ROS 传输开销，需通过运行数据核查。默认 `diagnostics.mpc_frame=false`。诊断发布使用 SensorDataQoS / best effort，避免可靠诊断订阅积压；丢记录通过 frame_id/序号缺口标记。

## 编译与启动

在微机仓库根目录 `/home/rm/rm_vision_mpc/rm_vision`：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon --log-base log/yaw_diag_stage build \
  --build-base build/yaw_diag_stage --install-base install/yaw_diag_stage \
  --packages-select rm_serial_driver rm_vision_bringup --symlink-install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

先保持遥控器 S、摩擦轮关闭。确认云台 USB 在视觉微机枚举，退出现有本工程串口节点，再启动唯一实例：

```bash
bash tools/start_yaw_diagnostics.sh
```

脚本启动前检查配置中的 USB 设备是否存在，缺失时直接报错，不再先启动整套相机。脚本使用独立 `yaw_diag_stage` overlay，设置 `aim_reference_mode:=line_of_sight` 和 `mpc_frame_diagnostics:=true`，权重继续为 30 / 0.8 / 0.04 / 0.2。不是 MCU 运行 TinyMPC。本工程现有求解器仍是 `MpcPlanner`。

另开终端进行只读记录，文件名每次换新：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/record_mpc_frames.py --duration 90 --output logs/yaw_capture_001/frames.jsonl
```

记录器不占用 USB，不发控制指令；订阅原子帧，写 JSONL 和 CSV，并以 10 Hz 发布 `/mpc_frame/<字段>/data`。输入超过 0.2 秒未更新时曲线用 NaN 表示。累计跳变计数保留短暂异常，避免 10 Hz 绘图遗漏 46 Hz 单帧尖峰。

| PlotJuggler 曲线 | 用途 |
| --- | --- |
| yaw_reference_rad / yaw_plan_rad / yaw_command_rad / yaw_feedback_rad | 同帧参考、规划、发送、最近姿态 |
| pitch_reference_rad / pitch_plan_rad / pitch_command_rad / pitch_feedback_rad | Pitch 对照 |
| yaw_step_deg / yaw_step_bound_deg | 相邻有效 A6 的最短角差与速度上限乘实际间隔 |
| yaw_jump_count / max_yaw_step_deg | 累计连续性异常与最大角差 |
| initial_yaw_rate / initial_yaw_rate_clipped / reference_switches | 窗口初速裁剪与候选切换 |
| valid_at_send / snapshot_age_ms / feedback_transport_age_ms | 历史发送状态及观测时效 |

邻帧检查要求同 run_id、frame_id 连续、uint16 序号连续且间隔不超过前一帧 TTL。失锁、缺包、重获和新进程单独标记，不能用它们得出连续性通过。Yaw 跨 ±π 使用最短角差，Pitch 不按 2π 等价。

## 重放与判读

```bash
python3 tools/replay_mpc_frames.py logs/yaw_capture_001/frames.jsonl \
  --output logs/yaw_capture_001/replay-report.json
```

工具在临时目录编译实际 C++ 参考构造器、现有 MPC、时效契约与 A6/CRC 封包器；不启动 ROS、不打开设备。使用捕获的输入、参数和真实规划耗时复现输出。逐帧比较完整参考、候选索引、原始求解结果、失效原因和最终 HEX。差异导致非零退出；连续性异常单独列出，**重放一致不等于规划连续或实车通过**。

诊断顺序：

1. 中点参考已经跳变：查原 Target、候选选择与目标重获。
2. 参考平滑而规划跳变：查初始状态、窗口和求解器；不能先增大权重掩盖。
3. 规划稳定而发送变化：查有效期、数值契约及封包。
4. 发送平滑但动作无力/抖动：需要下位机接纳状态、实际速度/电流/保护码；仅 5A 姿态不足以定因。

## 本轮验证与限制（2026-12-02）

- `tools/test_reference_parity.py` 将共享参考构造器与改动前 Git 源码循环对比，600 个窗口 / 60,000 点，最大数值差 0。
- `tools/test_world_contract.py`：4 组主机测试通过，新增诊断 C++ 133 项检查；原世界角契约也在两种包格式下通过。
- `tools/test_mpc_frame_tools.py`：17 项测试，包括真实求解器 0→2.4 rad 阶跃的异常检测、序号回绕、±π、断流重获、篡改字节及严格 JSON。
- 两个 ROS 包独立构建成功，4/4 CTest 功能测试通过；不代表全部 lint、MCU 构建或硬件验收。
- 原求解器仍可在相邻 22 ms 消息之间直接跳约 137.51°，同时角速度/加速度为零。该缺陷本轮只复现、记录，不改求解器或控制参数。它证明跨消息连续性未受现有单次求解约束，不证明现场每次抖动都由同一原因导致。
- 实采启动失败：视觉微机没有 `/dev/ttyACM0`，`lsusb` 也没有 C 板设备；串口节点报 `open: No such file or directory`。本轮未取得有效同步实采帧，不能宣布 USB/MCU 链路已通过。
- 完整帧诊断尚需恢复 USB 后验证运行开销、订阅完整率和实际字节重放；C 档机械复测尚未进行。

下一阶段先恢复 USB，S 档捕获同步数据并重放；确认异常来源后，再设计基于状态的跨帧连续性修复。5A 的 0.01 rad 量化不能用来评价更细的机械抖动。本轮不调整权重、下位机 PID、机械符号、零位、限位、齿比或发射联锁。
