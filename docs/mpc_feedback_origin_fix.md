# MPC 当前状态起点与 Yaw 接口修复（2026-12-03）

这是工作分支修复记录，不是新的内部发布版。上位机分支 `fix/mpc-feedback-origin-20261202`，起点 `aa5139e45764d064a88d89f816eaa85ed89859f1`；配套下位机分支 `fix/a6-yaw-control-basis-20261203`。现阶段纯视线跟踪，不增加自动发射。

## 原因与改动

旧规划器从参考窗口的第一个点（约当前时刻前 0.5 秒）初始化，采用参考轨迹的角差作为初速度；最近装甲板候选切换会把位置离散跳变解释成速度。旧数据复现：窗口中点仅移动 0.28°，A6 角却跳变 143.18°。

当前生产路径改为：5A 世界角反馈 → 基于主机接收时间的速度估计 → 当前状态作为 MPC 起点 → 向前参考窗口 → 输出起点角/速度及首段加速度 → 原 A6 报文。窗口内固定同一装甲板候选，跨帧重新选择。首段加速度在 40ms 指令保持范围内满足原速度/加速度限制，前一次控制纳入已有加速度变化成本；没有修改权重。

5A 未增加角速度传感器数据，估计速度不是陀螺仪实测。至少 3 个有间隔样本、20ms 跨度才准入；过期、突发堆积、角度异常会明确撤销有效性。日志同时记录原始拟合、限幅估计、初始化失败原因和上一控制。MCU 的 IMU、遥控、电机反馈保护仍独立生效。

本工程实际求解器为 `MpcPlanner` 中的投影梯度双积分模型 MPC，并非链接 TinyMPC C 库。本轮修正轨迹执行接口和状态起点，不替换求解库。

下位机根据 S 档手动测试核定了 Yaw：世界角与 GM6020 转子同向，斜率匹配原72/60齿比。云台发送 A6 时撤销解析器私有符号，再进入原底盘 `world_yaw + pi` 坐标；速度与加速度同向转换。原控制、符号宏、机械零位、齿比不改。不要在上位机再取反或加 π。

## 使用当前构建

```bash
cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select rm_serial_driver rm_vision_bringup \
  --symlink-install --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
# 操作者先保持 S，关闭摩擦轮，USB 接云台 C 板：
bash tools/start_mpc_feedback.sh
```

`start_mpc_los.sh`、`start_yaw_diagnostics.sh` 均调用该入口，避免旧 overlay 覆盖新默认构建。入口拒绝重复启动串口节点，检查 USB 设备存在，并明确使用 `line_of_sight`。

## 记录与绘图

另一个终端 source 同一 ROS 环境，运行：

```bash
python3 tools/record_mpc_frames.py --output logs/acceptance/frames.jsonl --duration 30
python3 tools/check_feedback_output.py logs/acceptance/frames.jsonl --output logs/acceptance/bounds.json
python3 tools/replay_mpc_frames.py logs/acceptance/frames.jsonl --output logs/acceptance/replay.json
```

PlotJuggler 选择 ROS2 Topic Subscriber，订阅 `/mpc_frame/` 标量。Yaw 图选 `yaw_reference_rad`、`yaw_plan_rad`、`yaw_command_rad`、`yaw_feedback_rad`；Pitch 图同名换成 pitch。健康图选 `valid_at_send`、`feedback_transport_age_ms`、`yaw_jump_count`。实时标量是 10Hz 可视化，逐帧验收以 JSONL 和独立回放为准。

5A 没有遥控档位、传感器时间或执行 ACK，单靠上位机图不能证明底盘执行状态；需要同步探针读取。此次没有修改 A6/5A 字节布局、CRC、40ms TTL 或 MCU PID/力矩参数。

## 已验证及限制

| 层次 | 结果 |
|---|---|
| CTest 五套功能测试 | 5/5，通过；其中反馈起点 1178 项、诊断133项、参考18项、世界协议75项 |
| Python 诊断/回放测试 | 22/22，通过 |
| 世界接口主机测试 | 6 套通过，含真实 MCU 解析器 68 项 |
| 上位机真实 C++ → 双板真实 C | 12 组通过；原点、±π、导数、Pitch边界、CAN乱序/缺帧等 |
| ROS2 默认构建 | serial/bringup 两包成功；有一条 ament 安装目录建议，不是编译错误 |
| Keil | 两板各0错误0警告；云台新固件回读一致，底盘保持原匹配二进制 |
| 2026-12-02 S档有目标 | 918/918有效，0跳变，最大相邻Yaw步进0.3116° |
| 2026-12-03 S档30秒 | 1380帧，1250有效，130帧为目标丢失；全部初始化就绪，0越界/回放差异/跳变，最大Yaw步进0.4010° |
| 新版C档闭环运动 | 尚待操作者短时测试，不能以S档或仿真替代 |

旧捕获数据反事实重规划中，2029帧只有1141有效，550帧因记录的5A采样稀疏而预热失败；不能把该结果解释为实时反馈可用性。实时完整数据的结果单独列于上表。理想闭环模型单测也不等于实车通过。

当前 S 档下探针确认：A6 接收计数持续增加、拒绝数与CRC错误为0、5A发送完成数持续增加、两板为S，Yaw实际输出0，CAN错误为0。新板数据与回放见 `logs/mpc_feedback_20261203_142729/`；运行日志与设备备份不提交，不上传公共平台。

## 下一步

固定目标，小幅误差，操作者切 C 约3秒再回 S；记录参考、反馈、速度、有效性和下位机控制输出。先验收方向和进入/退出过程，再增加运动幅度，最后才讨论调整 MPC 权重。出现跳变立即 S。原有弹道模式继续保留，此轮没有调整弹道或火控参数。

## 后续已捕获C档：未通过运动验收

本轮C档有效捕获736帧、703帧有效，双板同步采样157个底盘C档样本。目标Yaw范围约16.11°，规划Yaw仅0.665°；Yaw采样RPM全0，电流指令-548～271，执行轨迹147个样本，CAN无错误。云台执行门153/154个C样本为开，DM状态正常且拒绝计数46未新增。操作者反馈“无反应或无力”。

这支持“每帧把规划起点/输出角速度重新锚到反馈，使参考推进不足”的判断，尚不能排除机械静摩擦等影响。当前版本不能宣称运动调通；下一步需要离线复现执行接口，而不是通过加大PID掩盖。PlotJuggler波形已保存，查看终端见 [可见监控](visible_aim_monitor.md)。
