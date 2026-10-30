"""Joystick UDP receiver: joystick JSON on port 5005 -> /rov/input/joystick.

Sender (operator PC) sends:
    {"surge": 0.5, "sway": 0.0, "heave": 0.0, "yaw": 0.0,
     "arm_button": false, "alt_hold_button": false, "grip_button": false,
     "joystick_present": true}

Run:
    ros2 run rovros joyudp_node
"""

import json
import socket
import time

import rclpy
from rclpy.node import Node

from rov_msgs.msg import ROVControl

UDP_PORT = 5005
TOPIC = '/rov/input/joystick'


class JoystickUDPNode(Node):

    def __init__(self):
        super().__init__('joystick_udp_node')

        self.publisher = self.create_publisher(ROVControl, TOPIC, 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', UDP_PORT))
        self.sock.setblocking(False)

        self.packet_count = 0
        self.last_packet_time = None

        self.timer = self.create_timer(0.005, self.receive)     #poll 200 Hz
        self.status_timer = self.create_timer(1.0, self.log_status)

        self.get_logger().info(f'Joystick UDP listening on 0.0.0.0:{UDP_PORT}')

    def receive(self):
        try:
            data, _ = self.sock.recvfrom(4096)
        except BlockingIOError:
            return
        except OSError as e:
            self.get_logger().error(f'UDP error: {e}')
            return

        self.packet_count += 1
        self.last_packet_time = time.monotonic()

        try:
            self.publish_command(json.loads(data.decode('utf-8')))
        except json.JSONDecodeError:
            self.get_logger().warning('Invalid JSON received')
        except Exception as e:
            self.get_logger().error(f'Parse error: {e}')

    def publish_command(self, data: dict):
        msg = ROVControl()

        #hardware presence
        msg.joystick_present = bool(data.get('joystick_present', False))
        msg.keyboard_present = False

        #movement [-1, +1]
        msg.surge = float(data.get('surge', 0.0))
        msg.sway = float(data.get('sway', 0.0))
        msg.heave = float(data.get('heave', 0.0))
        msg.yaw = float(data.get('yaw', 0.0))
        msg.roll = 0.0
        msg.pitch = 0.0

        #raw buttons, toggling is done by failsafe node
        msg.arm_button = bool(data.get('arm_button', False))
        msg.alt_hold_button = bool(data.get('alt_hold_button', False))
        msg.grip_button = bool(data.get('grip_button', False))

        self.publisher.publish(msg)

    def log_status(self):
        if self.last_packet_time is None:
            status = 'WAITING'
        else:
            status = f'last packet {time.monotonic() - self.last_packet_time:.2f}s ago'
        self.get_logger().info(f'[JOYSTICK] {status} | packets={self.packet_count}')

    def destroy_node(self):
        try:
            self.sock.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JoystickUDPNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
