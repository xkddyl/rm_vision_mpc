#!/usr/bin/env python3
"""Read-only MPC telemetry; publishes diagnostic scalars, never control targets."""
import argparse
import csv
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray, String
from tf2_msgs.msg import TFMessage
from auto_aim_interfaces.msg import Target, YoloBoxes


class Monitor(Node):
    def __init__(self, output):
        super().__init__('mpc_live_monitor')
        self.state = {}
        self.status = 'not_received'
        self.started = time.monotonic()
        self.names = [
            'boxes', 'tracking', 'a6_valid', 'a6_age_ms', 'a6_ttl_ms',
            'feedback_age_ms', 'target_age_ms', 'planning_ms', 'line_of_sight',
            'yaw_reference_rad', 'yaw_command_rad', 'yaw_feedback_rad',
            'pitch_reference_rad', 'pitch_command_rad', 'pitch_feedback_rad',
            'yaw_speed_rad_s', 'pitch_speed_rad_s', 'yaw_acc_rad_s2', 'pitch_acc_rad_s2',
            'yaw_error_deg', 'pitch_error_deg',
            'yaw_rate_feedback_rad_s', 'pitch_rate_feedback_rad_s']
        self.pubs = {name: self.create_publisher(Float64, '/mpc_monitor/' + name, 10)
                     for name in self.names}
        for msg, topic, callback in [
            (Target, '/tracker/target', self.target),
            (YoloBoxes, '/detector/yolo_boxes', self.boxes),
            (TFMessage, '/tf', self.tf),
            (Float64MultiArray, '/serial_driver/trajectory', self.trajectory),
            (Float64MultiArray, '/serial_driver/reference_debug', self.reference),
            (Float64MultiArray, '/serial_driver/gimbal_rate', self.gimbal_rate),
            (String, '/serial_driver/planner_status', self.planner)]:
            self.create_subscription(msg, topic, callback, qos_profile_sensor_data)
        output.parent.mkdir(parents=True, exist_ok=True)
        self.file = output.open('w', newline='', buffering=1)
        self.writer = csv.DictWriter(self.file, fieldnames=['time_s'] + self.names + ['planner_status'])
        self.writer.writeheader()
        self.create_timer(0.05, self.tick)

    def store(self, key, value):
        self.state[key] = (time.monotonic(), value)

    def latest(self, key, ttl=0.05):
        t, value = self.state.get(key, (0.0, None))
        return value if time.monotonic() - t <= ttl else None

    def target(self, msg):
        age = (self.get_clock().now().nanoseconds -
               (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)) / 1e6
        self.store('target', (float(msg.tracking), age))

    def boxes(self, msg):
        self.store('boxes', float(len(msg.boxes)))

    def planner(self, msg):
        self.status = msg.data

    def tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id != 'odom' or t.child_frame_id != 'gimbal_link':
                continue
            q = t.transform.rotation
            pitch = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            stamp = t.header.stamp.sec * 1_000_000_000 + t.header.stamp.nanosec
            self.store('feedback', (yaw, pitch, stamp))

    def trajectory(self, msg):
        if len(msg.data) == 11:
            self.store('a6', list(msg.data))

    def reference(self, msg):
        if len(msg.data) == 4:
            self.store('reference', list(msg.data))

    def gimbal_rate(self, msg):
        if len(msg.data) >= 3:
            self.store('gimbal_rate', list(msg.data[:3]))

    def tick(self):
        row = {name: float('nan') for name in self.names}
        row.update(time_s=time.monotonic()-self.started, planner_status=self.status,
                   a6_valid=0., tracking=0.)
        boxes = self.latest('boxes')
        if boxes is not None:
            row['boxes'] = boxes
        target = self.latest('target')
        if target:
            row['tracking'], row['target_age_ms'] = target
        ref = self.latest('reference')
        if ref:
            row['yaw_reference_rad'], row['pitch_reference_rad'], row['planning_ms'], row['line_of_sight'] = ref
        feedback = self.latest('feedback')
        if feedback:
            row['feedback_age_ms'] = max(0., (self.get_clock().now().nanoseconds-feedback[2])/1e6)
            if row['feedback_age_ms'] <= 50.:
                row['yaw_feedback_rad'], row['pitch_feedback_rad'] = feedback[:2]
        command = self.latest('a6')
        gimbal_rate = self.latest('gimbal_rate')
        if gimbal_rate:
            row['yaw_rate_feedback_rad_s'] = gimbal_rate[0]
            row['pitch_rate_feedback_rad_s'] = gimbal_rate[1]
        if command:
            row['a6_age_ms'], row['a6_ttl_ms'] = command[3:5]
            received = self.state['a6'][0]
            fresh = command[3] + (time.monotonic()-received)*1000. <= command[4]
            row['a6_valid'] = float(bool(command[0]) and fresh)
            if row['a6_valid']:
                for name, value in zip(['yaw_command_rad','pitch_command_rad','yaw_speed_rad_s',
                                        'pitch_speed_rad_s','yaw_acc_rad_s2','pitch_acc_rad_s2'], command[5:]):
                    row[name] = value
                row['yaw_error_deg'] = math.degrees(math.remainder(
                    row['yaw_command_rad']-row['yaw_feedback_rad'], 2*math.pi))
                row['pitch_error_deg'] = math.degrees(row['pitch_command_rad']-row['pitch_feedback_rad'])
        for name, pub in self.pubs.items():
            pub.publish(Float64(data=row[name]))
        self.writer.writerow(row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('logs/mpc_live.csv'))
    parser.add_argument('--duration', type=float, default=0.)
    args = parser.parse_args()
    rclpy.init()
    node = Monitor(args.output)
    try:
        while rclpy.ok() and (args.duration <= 0 or time.monotonic()-node.started < args.duration):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
