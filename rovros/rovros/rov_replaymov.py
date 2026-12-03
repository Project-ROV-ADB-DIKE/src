"""Putar ulang CSV hasil recordmov ke /rov/control/command.

Run:
    ros2 run rovros replaymov_node --ros-args -p path:=$HOME/rovros2_ws/rov_runs/gate1.csv

Parameter:
    path   lokasi CSV
    speed  pengali waktu, default 1.0
    loop   ulang terus, default false

Jalankan tanpa failsafe_node: dua-duanya menulis ke topik yang sama.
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
BOOL_FIELDS = ('arm', 'alt_hold')
DEFAULT_PATH = '~/rovros2_ws/rov_runs/run1.csv'
RATE = 50.0     #Hz


class ReplayMovNode(Node):

    def __init__(self):
        super().__init__('rov_replaymov_node')

        self.declare_parameter('path', DEFAULT_PATH)
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('loop', False)

        self.path = os.path.abspath(os.path.expanduser(
            self.get_parameter('path').value))
        self.speed = max(0.1, float(self.get_parameter('speed').value))
        self.loop = bool(self.get_parameter('loop').value)

        self.rows = self.load(self.path)
        self.duration = self.rows[-1][0]

        self.index = 0
        self.current = None
        self.start_time = None
        self.end_time = None

        self.pub = self.create_publisher(ROVControl, TOPIC, 10)
        self.timer = self.create_timer(1.0 / RATE, self.tick)

        self.get_logger().info(
            f'Replay {self.path}: {len(self.rows)} rows, '
            f'{self.duration:.1f} s, speed={self.speed}, loop={self.loop}'
        )

    def load(self, path):
        if not os.path.isfile(path):
            self.get_logger().error(f'Recording not found: {path}')
            raise RuntimeError('Recording not found')

        try:
            with open(path, newline='') as file:
                reader = csv.DictReader(file)
                missing = [f for f in ['t'] + FIELDS
                           if f not in (reader.fieldnames or [])]
                if missing:
                    self.get_logger().error(
                        f'Missing columns in {path}: {", ".join(missing)}')
                    raise RuntimeError('Invalid CSV')

                rows = []
                for line, data in enumerate(reader, start=2):
                    try:
                        rows.append((float(data['t']),
                                     {f: float(data[f]) for f in FIELDS}))
                    except (TypeError, ValueError):
                        self.get_logger().error(f'Bad row {line} in {path}')
                        raise RuntimeError('Invalid CSV row')
        except OSError as error:
            self.get_logger().error(f'Cannot read {path}: {error}')
            raise RuntimeError('Cannot read recording')

        if not rows:
            self.get_logger().error(f'Empty recording: {path}')
            raise RuntimeError('Empty recording')

        return rows

    def tick(self):
        now = time.monotonic()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('Replay started')

        #semua baris sudah dikirim: tahan sebentar, lalu tutup atau ulang
        if self.index >= len(self.rows) and self.end_time is not None:
            if now - self.end_time >= 0.5 / RATE:
                if not self.loop:
                    self.finish()
                    return
                self.index = 0
                self.current = None
                self.start_time = now
                self.end_time = None
                self.get_logger().info('Replay restarted')

        played = (now - self.start_time) * self.speed

        while self.index < len(self.rows) and self.rows[self.index][0] <= played:
            self.current = self.rows[self.index][1]
            self.index += 1

        if self.current is not None:
            self.pub.publish(self.make_msg(self.current))

        if self.index >= len(self.rows) and self.end_time is None:
            self.end_time = now

    @staticmethod
    def make_msg(values):
        msg = ROVControl()
        for field in FIELDS:
            if field in BOOL_FIELDS:
                setattr(msg, field, bool(values[field]))
            else:
                setattr(msg, field, values[field])
        return msg

    def finish(self):
        self.timer.cancel()
        self.pub.publish(ROVControl())     #netral: disarm + MANUAL
        self.get_logger().info('Replay done (neutral sent)')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = ReplayMovNode()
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
