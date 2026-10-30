"""Depth node: publishes water depth and pressure as /rov/sensor/depth.

Depth is measured relative to the pressure recorded at startup,
so 0 m means "same depth as when the ROV was powered on" (surface).
"""

import rclpy
from rclpy.node import Node

from pymavlink import mavutil
from rov_msgs.msg import ROVDepth

#Sea water density (kg/m^3) and gravity (m/s^2) for depth conversion
WATER_DENSITY = 1025.0
GRAVITY = 9.81


class ROVDepthNode(Node):

    def __init__(self):
        super().__init__('rov_depth_node')

        self.publisher = self.create_publisher(ROVDepth, 'rov/sensor/depth', 10)

        #mavlink-router endpoint 14552 (see scripts/start_mavlink_router.sh)
        self.master = mavutil.mavlink_connection('127.0.0.1:14552', baud=57600)
        self.master.wait_heartbeat()
        self.get_logger().info('Connected to Pixhawk (depth)')

        #Pressure at startup = surface reference (Pa)
        self.surface_pressure = None

        self.timer = self.create_timer(0.1, self.publish_depth)  #10 Hz

    def publish_depth(self):
        #Non-blocking: never stall the ROS executor
        msg = self.master.recv_match(type='SCALED_PRESSURE2', blocking=False)
        if msg is None:
            return

        pressure_pa = msg.press_abs * 100.0

        if self.surface_pressure is None:
            self.surface_pressure = pressure_pa
            self.get_logger().info(
                f'Surface pressure baseline: {self.surface_pressure:.0f} Pa'
            )

        out = ROVDepth()
        out.pressure = pressure_pa
        out.depth = (pressure_pa - self.surface_pressure) / (WATER_DENSITY * GRAVITY)
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ROVDepthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
