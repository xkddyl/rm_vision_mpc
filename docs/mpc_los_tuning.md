# 纯视线跟踪与 MPC 调参记录（2026-12-02）

## 本轮结果

已经启动纯视线自瞄、只读监测器和带 ROS 2 数据源的 PlotJuggler 4。当前应保持 **S 档**；Yaw 尚未通过连续性验收，不继续做 C 档运动测试。

- 摄像头/目标消息约 46 Hz；5A 姿态 TF 约 100 Hz。
- 初次镜头拍到天花板，没有装甲板；举起点亮装甲板后，曾连续约 30 秒检测到 1 块装甲板，tracking 与 A6 有效标记均为 1。
- 该稳定窗口的 A6 包龄约 4～10 ms，规划耗时约 1.8～7.6 ms。包龄是发送侧计算值，不代表 MCU 已接收或执行。
- 用户短时 C 档观察：Pitch 正常，Yaw 移动范围小、无力、有抖动。用户随后确认已回 S。
- 全速 A6 观测中发现相邻 Yaw 指令约 137～146° 的突跳。不能仅据此认定 Yaw 电机/PID 有问题。
- 用实际 MpcPlanner 对相邻两帧常值参考 0 和 2.4 rad 做离线诊断：输出直接跳变 2.4 rad（137.51°），速度/加速度仍为 0。46 Hz、5 rad/s 时单周期可达角差约 0.1087 rad。**跨报文连续性诊断未通过。**
- 后续记录的 20 秒静止目标输入共 921 个有效样本，离线重放没有复现上述突跳（最大规划/中点参考差约 0.018°）。这不能证明运动、丢失重获或候选切换时正确，也不能证明候选选择是这次异常的唯一原因。

## 当前真正运行的算法

当前调用的是仓库自带 `MpcPlanner`（投影梯度求解），**没有调用 TinyMPC 库**。

```mermaid
flowchart LR
  A[相机约46Hz] --> B[YOLO检测与跟踪]
  B --> C[目标预测与装甲板候选选择]
  C --> D[纯视线角 / 弹道角]
  D --> E[MpcPlanner参考规划]
  E --> F[A6 USB]
  F --> G[下位机原有Pitch/Yaw控制]
  G --> H[5A姿态反馈]
  H --> B
  H --> J[PlotJuggler只读观测]
  E --> J
```

5A 姿态用于 TF 和绘图；当前 `MpcPlanner::solve()` 的初始状态来自参考数组首点及其差分速度，没有接收实际云台角/角速度状态。它限制单次求解内的速度和加速度，却未限制两次求解输出之间的角度跳变。`reset()` 当前没有保存/清除的 warm-start 状态。

`horizon=100`、`dt=0.01` 对应约 1 秒的参考窗口，输出取中段；`dt` 不是 USB 发送周期。发送由目标消息驱动，约 46 Hz。修改 horizon/dt 会改变参考窗口与中点对齐，不能当作单纯提高控制频率。

## 本轮代码改动

- 新增 `aim.reference_mode`：默认 `ballistic` 保持旧行为；本轮明确选择 `line_of_sight`。
- 视线模式只计算 `yaw=atan2(y,x)`、`pitch=-atan2(z,hypot(x,y))`，不加入弹丸飞行时间或重力抬角。
- 保留已有世界 Pitch / 5A 方向约定；不做 DM 机械位置转换。
- 目标消息年龄和 `aim.system_delay` 仍参与预测；它们是控制/处理延迟，与弹丸飞行时间不同。
- 未改变已有装甲板候选选择策略。其在跨帧突跳中的作用需要运动输入重放进一步确认。
- 增加 `reference_debug` 与具名监测话题，避免只看到匿名数组下标。
- MPC 与构造时读取的瞄准参数明确标记 startup-only，防止 `ros2 param set` 显示修改却未更新运行求解器。
- 增加视线几何主机测试和启动参数入口。没有修改 MPC 权重、下位机 PID、机械零位、齿比、A6/5A 字节布局、CAN ID 或发射逻辑。

## 启动、停止与构建

当前测试程序在独立 overlay，原有默认 build/install 二进制未被覆盖。已经运行时不要重复启动或重复打开 USB。

构建：

```bash
cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon --log-base log/los_stage build \
  --build-base build/los_stage --install-base install/los_stage \
  --packages-select rm_serial_driver rm_vision_bringup --symlink-install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

需要重新启动时，先在 S 档停止现有 bringup；本轮后台进程信息在 `logs/los_runtime_20261202.json`。人工在终端运行的新会话可用 Ctrl+C 正常停止。

```bash
bash tools/start_mpc_los.sh
```

它加载 `install/los_stage`，选择视线模式，并拒绝在已有 serial_driver 时启动第二套串口程序。先修复连续性，再进行后续 C 档验收。

只读监测器（已运行，不要重复启动）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/mpc_live_monitor.py --output logs/mpc_live.csv
```

绘图必须从正确的 ROS 环境启动，避免复制 PlotJuggler 自身的嵌入式 `PYTHONHOME` 到 ROS 启动脚本。未加载 ROS 环境时，ROS 2 插件曾因找不到共享库而无法加载。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
/opt/plotjuggler4/bin/plotjuggler4 --mcp --nosplash \
  --layout /home/rm/rm_vision_mpc/rm_vision/logs/mpc_los_live.pj4.xml
```

布局和数据保存在微机本地，没有上传外部平台。

## 绘图怎么看

新 PlotJuggler 窗口的七组曲线：

| 标签 | 关键曲线 | 含义 |
| --- | --- | --- |
| MPC 链路与目标 | boxes、tracking、a6_valid、line_of_sight | 检测数量、跟踪、发送参考有效性、是否视线模式 |
| MPC 时效与耗时 ms | a6_age_ms、a6_ttl_ms、planning_ms、target_age_ms、feedback_age_ms | 区分输入陈旧、规划超时和反馈中断 |
| Yaw 视线-规划-反馈 rad | yaw_reference、yaw_command、yaw_feedback | 对照参考、中间规划结果、5A 姿态 |
| Pitch 视线-规划-反馈 rad | pitch_reference、pitch_command、pitch_feedback | 同上 |
| 两轴规划角速度 rad/s | yaw_speed、pitch_speed | A6 规划速度，不能当成真实电机速度 |
| 两轴规划角加速度 rad/s² | yaw_acc、pitch_acc | A6 规划加速度 |
| 参考与反馈差值 deg | yaw_error、pitch_error | S 档不评价执行；C 档仍需结合 MCU 是否接纳参考 |

具名标量在 `/mpc_monitor/<名字>/data`。`reference_debug` 四列为当前参考窗口中点的 Yaw、Pitch、规划耗时 ms、视线模式标记。它与 A6 debug 是异步 ROS 话题，不构成原子同步或 MCU ACK。监测器空值/超时使用 NaN，不伪装成真实零角度。

5A 角度量化约为 0.01 rad（0.573°），不要用这组反馈评价远低于该分辨率的机械抖动。必要时下一阶段接入实际编码器/陀螺仪遥测；本轮没有改变反馈报文。

## 如何调参数

**当前先修连续性，再调权重。不能把“权重调大”当作跨帧跳变的修复。**

| 参数 | 保留的基线 | 调节作用与边界 |
| --- | --- | --- |
| `mpc.angle_weight` | 30.0 | 参考角误差惩罚；增大通常更贴近参考，也可能更跟随输入噪声 |
| `mpc.speed_weight` | 0.8 | 跟踪参考差分速度；不是下位机速度 PID，也不是机械阻尼 |
| `mpc.acceleration_weight` | 0.04 | 大加速度惩罚；增大会更温和，也可能增加滞后 |
| `mpc.jerk_weight` | 0.2 | 相邻离散加速度差惩罚，仅作用于一次求解内部，不能保证相邻 A6 连续 |
| `aim.system_delay` | 0.03 s | 控制/处理延迟预测；需要测量，不用它掩盖零位或时间戳错误 |

连续性验收后，每次只改一个量约 10～20%，重复同一段慢速左右运动。记录目标持续率、有效 A6 比例、最大角度突跳、误差 RMS/峰值和规划耗时，再比较是否改善。静止目标不能单独用来整定全部权重。

例如只试平滑权重，其他量保持基线（**本轮没有应用这个试验值**）：

```bash
bash tools/start_mpc_los.sh mpc_jerk_weight:=0.24
```

运行时 `ros2 param describe /serial_driver mpc.angle_weight` 会显示 Read only。修改启动项或 YAML 并重启相应会话，随后用 `ros2 param get` 核对实际值。原有速度/加速度上限 5、0.6 rad/s 和 20、8 rad/s²，TTL=40 ms、世界坐标范围保持原值。

## 下一阶段必须补齐的内容

1. 明确规划初始状态：把最新姿态、可靠的角速度来源/估计及其新鲜度纳入状态接口，不能把参考首点当作实际云台状态。
2. 明确 A6 参考时刻和前向预测窗口，约束跨帧位置/速度/加速度的连续性；处理失锁、重获和候选切换。
3. 在 PC 上覆盖阶跃、候选切换、±π、断流和状态失效，再做 S 档只读核对。
4. 短时 C 档复测通过后，才依上述顺序整定权重；若规划参考已稳定而 Yaw 仍无力，再采集下位机实际角速度、电流和保护状态。

## 验证范围

- `python3 tools/test_world_contract.py`：3 组主机回归通过，含新增 18 项视线几何检查、原串口测试及世界角契约测试。
- 独立 overlay：`rm_serial_driver`、`rm_vision_bringup` 两包构建成功；CTest 三个功能测试全部通过。未以此声称全部 lint 或实车验收通过。
- 额外跨帧连续性诊断：**失败**，退出码 2，结果在 `logs/mpc_continuity_probe.json`。
- 运行参数核对：`aim.reference_mode=line_of_sight`、`mpc.angle_weight=30.0`，startup-only 描述生效。
- 硬件验证：仅记录了本轮 S 档采样和用户一次短时 C 档观察；Pitch 用户报告正常，Yaw 未通过。没有烧录下位机、没有发射测试。
