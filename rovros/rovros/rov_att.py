"""Attitude node: publishes Pixhawk ATTITUDE as /rov/sensor/attitude (degrees)."""

import rclpy
from rclpy.node import Node
from numpy import rad2deg

from pymavlink import mavutil
from rov_msgs.msg import ROVAttitude


class ROVAttitudeNode(Node):

    def __init__(self):
        super().__init__('rov_attitude_node')

        self.publisher = self.create_publisher(ROVAttitude, 'rov/sensor/attitude', 10)

        #mavlink-router endpoint 14553 (see scripts/start_mavlink_router.sh)
        self.master = mavutil.mavlink_connection('127.0.0.1:14553', baud=57600)
        self.master.wait_heartbeat()
        self.get_logger().info('Connected to Pixhawk (attitude)')

        self.timer = self.create_timer(0.1, self.publish_attitude)  #10 Hz

    def publish_attitude(self):
        #Drain all pending messages so we publish the freshest data
        latest = None
        while True:
            msg = self.master.recv_match(type='ATTITUDE', blocking=False)
            if msg is None:
                break
            latest = msg

        if latest is None:
            return

        out = ROVAttitude()
        out.roll = rad2deg(latest.roll)
        out.pitch = rad2deg(latest.pitch)
        out.yaw = rad2deg(latest.yaw)
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ROVAttitudeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
