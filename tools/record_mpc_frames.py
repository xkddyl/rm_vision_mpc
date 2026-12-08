#!/usr/bin/env python3
"""Record synchronized planner frames; publish only diagnostic scalar topics."""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, String
from mpc_frame_analysis import FrameAnalyzer


class Recorder(Node):
    def __init__(self, path):
        super().__init__('mpc_frame_recorder')
        path.parent.mkdir(parents=True, exist_ok=True)
        self.raw = path.open('w')
        self.csv_file = path.with_suffix('.csv').open('w', newline='')
        self.writer = None
        self.analyzer = FrameAnalyzer()
        self.latest = None
        self.last_received = 0.
        self.count = 0
        self.names = ['valid_at_send', 'snapshot_age_ms', 'frame_id', 'sequence', 'initial_yaw_rate',
                      'initial_yaw_rate_clipped', 'reference_switches',
                      'yaw_plan_minus_reference_deg', 'yaw_step_deg', 'yaw_step_bound_deg',
                      'yaw_jump_count', 'max_yaw_step_deg', 'feedback_transport_age_ms',
                      'yaw_reference_rad', 'yaw_plan_rad', 'yaw_command_rad', 'yaw_feedback_rad',
                      'pitch_reference_rad', 'pitch_plan_rad', 'pitch_command_rad', 'pitch_feedback_rad']
        self.pubs = {key: self.create_publisher(Float64, '/mpc_frame/' + key, 10) for key in self.names}
        self.create_subscription(String, '/serial_driver/mpc_frame', self.frame, qos_profile_sensor_data)
        self.create_timer(.1, self.publish)
        self.create_timer(1., self.flush)

    def frame(self, msg):
        try:
            frame = json.loads(msg.data)
            row = self.analyzer.inspect(frame)
        except (ValueError, KeyError, TypeError, IndexError) as error:
            self.get_logger().error('Invalid diagnostic frame: ' + str(error))
            return
        self.raw.write(msg.data + '\n')
        row = dict(run_id=frame['run_id'], origin_steady_ns=frame['origin_steady_ns'], **row)
        if self.writer is None:
            self.writer = csv.DictWriter(self.csv_file, fieldnames=list(row))
            self.writer.writeheader()
        self.writer.writerow(row)
        self.latest = row
        self.count += 1
        self.last_received = time.monotonic()

    def publish(self):
        fresh = self.latest is not None and time.monotonic() - self.last_received < .2
        for name, pub in self.pubs.items():
            if name == 'snapshot_age_ms' and self.latest:
                value = (time.monotonic_ns() - self.latest['origin_steady_ns']) / 1e6
            else:
                value = self.latest.get('valid' if name == 'valid_at_send' else name) if fresh else math.nan
            pub.publish(Float64(data=float(value) if value is not None else math.nan))

    def flush(self):
        self.raw.flush()
        self.csv_file.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=45.)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder(args.output)
    start = time.monotonic()
    try:
        while rclpy.ok() and (args.duration <= 0 or time.monotonic()-start < args.duration):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.flush()
        node.raw.close()
        node.csv_file.close()
        print(json.dumps({'frames': node.count, 'yaw_jump_count': node.analyzer.jump_count,
                          'max_yaw_step_deg': node.analyzer.max_yaw_step_deg}), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
