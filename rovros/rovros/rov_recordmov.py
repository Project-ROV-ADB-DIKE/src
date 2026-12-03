"""Rekam /rov/control/command ke CSV.

Run:
    ros2 run rovros recordmov_node --ros-args -p path:=$HOME/rovros2_ws/rov_runs/gate1.csv

Parameter:
    path       lokasi CSV, folder dibuat otomatis
    overwrite  false: berhenti kalau file sudah ada
"""

import csv
import os
import time

import rclpy
from rclpy.node import Node

from rov_msgs.msg import ROVControl

TOPIC = '/rov/control/command'
FIELDS = ['surge', 'sway', 'heave', 'roll', 'pitch', 'yaw',
          'grip', 'arm', 'alt_hold']
DEFAULT_PATH = '~/rovros2_ws/rov_runs/run1.csv'
FLUSH_EVERY = 25        #baris, sekitar 0,5 detik
STATUS_INTERVAL = 1.0   #detik


class RecordMovNode(Node):

    def __init__(self):
        super().__init__('rov_recordmov_node')

        self.declare_parameter('path', DEFAULT_PATH)
        self.declare_parameter('overwrite', False)

        self.path = os.path.abspath(os.path.expanduser(
            self.get_parameter('path').value))
        overwrite = bool(self.get_parameter('overwrite').value)

        if os.path.exists(self.path) and not overwrite:
            self.get_logger().error(f'File already exists: {self.path}')
            self.get_logger().error('Use another name, or -p overwrite:=true')
            raise RuntimeError('Output file exists')

        os.makedirs(os.path.dirname(self.path), exist_ok=True)

        self.file = None
        try:
            self.file = open(self.path, 'w', newline='')
        except OSError as error:
            self.get_logger().error(f'Cannot open {self.path}: {error}')
            raise RuntimeError('Cannot open output file')

        self.writer = csv.writer(self.file)
        self.writer.writerow(['t'] + FIELDS)

        self.start_time = None
        self.rows = 0

        self.create_subscription(ROVControl, TOPIC, self.on_command, 50)
        self.create_timer(STATUS_INTERVAL, self.log_status)
        self.get_logger().info(f'Recording {TOPIC} -> {self.path}')

    def on_command(self, msg):
        now = time.monotonic()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('Recording started')

        row = [f'{now - self.start_time:.4f}']
        for field in FIELDS:
            value = getattr(msg, field)
            row.append(str(int(value)) if isinstance(value, bool)
                       else f'{value:.4f}')
        self.writer.writerow(row)

        self.rows += 1
        if self.rows % FLUSH_EVERY == 0:
            self.file.flush()

    def log_status(self):
        if self.start_time is None:
            self.get_logger().info('Waiting for command...')
            return
        duration = time.monotonic() - self.start_time
        self.get_logger().info(f'{self.rows} rows | {duration:.1f} s')

    def destroy_node(self):
        if self.file is not None and not self.file.closed:
            self.file.flush()
            self.file.close()
            duration = 0.0 if self.start_time is None else (
                time.monotonic() - self.start_time)
            self.get_logger().info(
                f'Saved {self.rows} rows ({duration:.1f} s) -> {self.path}'
            )
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = RecordMovNode()
    except RuntimeError:
        rclpy.shutdown()
        return

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
