# C档参考推进修复候选（2026-12-03）

上下位机均在独立 `fix/mpc-servo-reference-20261203` 分支。本候选尚未通过实车运动验收；禁止把下面的主机和回放数据视为实车通过。下位机基线 `f238afe`，上位机基线 `2ea9c68`。

## 已确认的问题

原测试将 MPC 加速度直接作用于理想双积分物理模型。实车执行接口则是位置、速度参考，经现有反馈/PID产生控制量。此前每帧把下发角和速度重新锚到实测，导致参考无法持续向目标推进。

实际C档数据：736帧中703有效，目标Yaw范围16.11°，规划角仅0.665°；底盘轨迹已经准入，Yaw电流指令-548～271、采样RPM为0。不能据此确定机械静摩擦的大小，但可确定发送参考几乎未推进。

## 两处配套修改

1. 上位机 `ReferenceState` 保存**已完整写出的参考状态**；下一次规划从该参考按时间外推，保持位置/速度连续。初次、目标失效、反馈失效、TTL间隔超限、串口换代/写入失败时重置，从新鲜反馈重新建立参考。反馈估计和轨迹参考是不同状态。MPC求解器、代价权重、A6限制未改。
2. 下位机 `trajectory_reference.h` 为两轴提供 C档参考衔接：首次准入、失效恢复、模式/会话切换时捕获当前位置，再按原速度/加速度限制跟随目标。该模块不求解MPC、不改变PID，不拥有或续期A6有效寿命。S/遥控、IMU、电机失联仍走原保护。

Yaw采用最短角差，坐标、72/60齿比和原控制增益不改。Pitch保持原机械范围-0.39～0.07 rad、原力矩上限、MCU反馈与重力补偿、MIT参数；限位外速度仍禁止。新模块仅整形参考，不增加自动发射。

USB A6 38B、5A 16B、CRC、CAN ID/字节字段和40ms时效契约均不变。**JSON诊断**新增schema3、`reference_initial`和`reference_carried`，用于区分反馈与连续参考；它不是USB报文。

## 构建及启动

上位机默认 `mpc.reference_progression=false`，避免旧下位机未安装入口衔接时误用。开启该参数必须配套烧录本候选的Gimbal和Chassis，两板都需要更新。旧启动入口继续默认关闭候选。

```bash
cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --build-base build/servo_stage --install-base install/servo_stage \
  --packages-select rm_serial_driver rm_vision_bringup --symlink-install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
# 两板配套更新并核对S后，退出旧launch：
bash tools/start_servo_reference.sh
```

此入口明确选择候选构建并开启推进，拒绝重复串口进程。真实固件状态与烧录记录应另查验，不可仅以启动脚本判断板上版本。未配套新下位机时保持关闭。

## 验证结果

| 验证层次 | 结果 |
|---|---|
| 下位机主机测试 | 20/20套通过，含参考衔接88130项、Pitch反馈1528项、Yaw原PID834项 |
| 原PID静止电机夹具 | 参考推进时Yaw原始电流指令峰值2637；这是模拟CAN输出，不是电机实测电流 |
| 上位机功能CTest | 6/6通过，新增参考状态702项；原1178项明确仅为运动学求解器测试 |
| Python诊断/回放 | 27/27通过，含schema1/2兼容和schema3逐字节回放、历史一致性 |
| 真实C++→真实双板C源码 | 12组通过；含坐标、导数、拒绝、撤销与CAN缺失/乱序 |
| 世界Pitch/真实MCU解析 | 6套通过，实际解析器68项 |
| ROS真实节点+伪串口 | 三场景通过：旧路径不推进，候选推进，反馈中断撤销后重建；Domain117、loopback、仅/dev/pts，不接真实USB |
| 实际C数据反事实重规划 | 703/736有效，原33帧目标失效保留，无独立检查错误；Yaw参考范围从0.665°变为13.411° |
| Keil Gimbal/Chassis | 均0错误0警告，HEX/BIN一致性检查通过 |
| 新固件实车运动 | 未验证 |

伪串口固定反馈Yaw为0：旧路径下发角最大0；候选约0.20776 rad。它证明实际ROS发送路径恢复了参考推进，不能证明真实电机响应或闭环稳定。

下位机BIN SHA256：Gimbal `352830d5e5fd535e670051839519a15f11bb609767dc3b59e5ebc5b770450d88`；Chassis `69808a12a8b2d0c6ae3509d7b511b448710dfe766984952b965526c32cc14886`。

上位机证据 `logs/servo-reference-20261203/`，下位机证据 `docs/validation/servo-reference-20261203/`。独立构建复用现有ROS依赖，有colcon overlay提示和ament安装目录建议，构建没有错误。

## 尚待验收

先备份并核对两板身份，S档更新匹配固件；再S档验证USB、CAN、有效目标和参考时效，最后由操作者短时切C，观察方向、进入/退出、跟随、抖动、保护和实际控制周期。不自动切C或开启火控。

机械不可达Pitch目标仍按原规则拒绝，5A仍未提供档位/执行ACK或真实角速度。必须区分上位机写入完成、MCU准入、实际电机运动。摩擦、负载、控制周期和机构共振仍需实车核验。

## 2026-12-03 live diagnostic recorder compatibility

The paired candidate emits schema3. The read-only FrameAnalyzer still accepted only schema1/2, so the recorder rejected new frames before saving them. It now accepts schema3 with the same scalar and continuity fields. Three added tests cover schema2/3 scalar parity, unknown-version rejection, and recording all 96 real C++ schema3 fixture frames. `python3 tools/test_mpc_frame_tools.py`: 30/30 passed. This changes no planner, control gains, A6/5A bytes, or firmware. The visible candidate launch and target recorder are running; S-mode reception is verified separately and does not validate motor motion.

## Latest hardware result and held-LOS follow-up

The real C trial failed motion acceptance. The launch is paused and both MCUs were rechecked in S, Yaw output zero. Cross-frame virtual armor switching is confirmed; a built, offline-tested held-current-armor LOS baseline is now explicit in the paired launcher. No sign/gain changed and no new C trial has run. See [held-LOS baseline and evidence](los_hold_bench_20261203.md).
