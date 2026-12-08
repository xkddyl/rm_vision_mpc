#!/usr/bin/env python3
"""Read-only terminal dashboard for the running aim process; never writes USB."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

class Status(Node):
    def __init__(self):
        super().__init__('aim_readonly_terminal')
        self.last = None
        self.received = 0
        self.last_time = 0.0
        self.create_subscription(String, '/serial_driver/mpc_frame', self.frame,
                                 qos_profile_sensor_data)
        self.create_timer(0.5, self.draw)

    def frame(self, msg):
        try:
            self.last = json.loads(msg.data)
            self.received += 1
            self.last_time = time.monotonic()
        except (ValueError, TypeError):
            pass

    def draw(self):
        f = self.last
        age = (time.monotonic() - self.last_time) * 1000 if f else math.inf
        text = ['自瞄实时监控（只读，不控制电机）',
                '本窗口 Ctrl+C 只退出监控；整车停止仍用遥控器 S。',
                '', f'诊断帧接收: {self.received}    最近更新: {age:.0f} ms']
        if f:
            w, fb, target = f['wire'], f['feedback'], f['target']
            text += [f"运行模式: 纯视线 / MPC    帧序号: {w['sequence']}",
                     f"目标: {target['id']}    tracking: {int(target['tracking'])}",
                     f"A6 主机有效: {int(w['valid'])}    主机写入完成: {int(w['write_complete'])}",
                     f"规划状态: {f['reason']}",
                     f"A6 age/TTL: {w['age_ms']} / {w['ttl_ms']} ms",
                     f"5A计数: {fb['counter']}    主机接收年龄: {fb['transport_age_ms']:.1f} ms"]
            ref = f['reference'][0] if f['reference'] else [math.nan, math.nan]
            plan = f['plan'] or [math.nan]*6
            actual = fb['rpy']
            text += ['', '                 目标视线       规划下发       5A反馈  （rad）',
                     f'Yaw          {ref[0]:12.4f} {plan[0]:12.4f} {actual[2]:12.4f}',
                     f'Pitch        {ref[1]:12.4f} {plan[1]:12.4f} {actual[1]:12.4f}',
                     f'规划速度     Yaw {plan[2]:.4f}   Pitch {plan[3]:.4f} rad/s',
                     f'规划加速度   Yaw {plan[4]:.4f}   Pitch {plan[5]:.4f} rad/s²']
        text += ['', '通信有数据 ≠ 电机已执行：5A没有档位/执行ACK，执行状态需看下位机。',
                 '正常调试请先保持 S，确认目标和有效性后再人工短时切 C。']
        print('\033[2J\033[H'+'\n'.join(text), flush=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=0)
    args = parser.parse_args()
    rclpy.init()
    node = Status()
    start = time.monotonic()
    try:
        while rclpy.ok() and (args.duration <= 0 or time.monotonic()-start < args.duration):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()
