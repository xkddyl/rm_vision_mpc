# 可见终端与实时波形

微机工程目录：`/home/rm/rm_vision_mpc/rm_vision`。当前自瞄可能由 SSH 后台启动；没有桌面启动终端，不代表程序未运行。核实应同时看进程、ROS诊断和下位机接收，而不是重复启动第二个串口节点。

## 查看已有进程

```bash
cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/aim_status_terminal.py
```

该工具只订阅 `/serial_driver/mpc_frame`，不打开 USB、不发布运动指令。查看 tracking、A6上帧有效位和时效、主机写入完成、5A计数、世界坐标的目标/规划/反馈角。`no_tracking_target` 表示没有跟踪目标；此时规划值显示 `nan`，不能当作串口故障。

日志位置：

```bash
run_dir="$(cat logs/mpc-feedback-current.txt)"
tail -n 80 -F "$run_dir/bringup.log"
```

这两个查看窗口的 Ctrl+C 只退出查看，不能作为整车停止键。下位机执行准入、遥控档位和真实电机状态不在5A中；以实体S和下位机监测为准。

## 下次需要真正前台启动

原自瞄未运行时，先保持S，在终端运行：

```bash
bash tools/start_mpc_feedback.sh
```

此窗口直接拥有 ROS launch，可用 Ctrl+C 停止该次程序。脚本会拒绝重复串口进程。不要在已有后台进程运行时再启动一次，也不要靠重启掩盖目标丢失。

## PlotJuggler

本轮已打开 ROS2实时流，并建立实时Yaw/Pitch、C档两轴回放、Yaw速度/RPM及电流页。布局保存到：

`logs/mpc_feedback_20261203_144509/mpc_waveforms.pj4.xml`

回放来自真实C档测试，当前跟随尚未通过验收。C档目标视线范围约16.11°，规划角范围仅0.665°；底盘有轨迹、有小电流输出而采样RPM为0。下一步应离线验证规划参考推进与下位机PID接口，不先提高原PID或力矩。实时页是诊断数据，回放页是已保存测试，两者不要混为当前电机运动。
