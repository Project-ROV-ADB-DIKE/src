"""Failsafe node: merges joystick + keyboard input into one safe command stream.

Inputs:
    /rov/input/joystick   (from joystick UDP receiver)
    /rov/input/keyboard   (from keyboard UDP receiver)
Output:
    /rov/control/command  (to control node)

Behavior:
    - joystick has priority over keyboard
    - if no input for TIMEOUT seconds -> publish neutral, disarm, reset toggles
    - arm / alt_hold / grip are edge-triggered toggles, state is kept here
"""

import time

import rclpy
from rclpy.node import Node

from rov_msgs.msg import ROVControl


class ROVFailsafeNode(Node):

    def __init__(self):
        super().__init__('rov_failsafe_node')

        self.TIMEOUT = 0.5  #seconds without input before failsafe

        #Latest message and arrival time per input source
        self.joy_msg = None
        self.keyboard_msg = None
        self.last_joy_time = None
        self.last_keyboard_time = None

        #Toggle states owned by this node
        self.arm_state = False
        self.alt_hold_state = False
        self.grip_state = -1.0  #-1 open, +1 close

        #Previous raw button values, for edge detection
        self.last_arm_button = False
        self.last_alt_button = False
        self.last_grip_button = False

        self.source = 'FAILSAFE'

        self.joy_sub = self.create_subscription(
            ROVControl, '/rov/input/joystick', self.joy_callback, 10
        )
        self.keyboard_sub = self.create_subscription(
            ROVControl, '/rov/input/keyboard', self.keyboard_callback, 10
        )
        self.pub = self.create_publisher(ROVControl, '/rov/control/command', 10)

        self.timer = self.create_timer(0.02, self.control_loop)  #50 Hz
        self.get_logger().info('Failsafe node ready')

    #------------------------------------------------------------------
    #Input callbacks
    #------------------------------------------------------------------

    def joy_callback(self, msg: ROVControl):
        self.joy_msg = msg
        self.last_joy_time = time.monotonic()

    def keyboard_callback(self, msg: ROVControl):
        self.keyboard_msg = msg
        self.last_keyboard_time = time.monotonic()

    #------------------------------------------------------------------
    #Main loop: 50 Hz
    #------------------------------------------------------------------

    def control_loop(self):
        now = time.monotonic()

        joy_alive = self.last_joy_time and now - self.last_joy_time < self.TIMEOUT
        keyboard_alive = self.last_keyboard_time and now - self.last_keyboard_time < self.TIMEOUT

        #Joystick wins over keyboard
        if joy_alive:
            source, msg = 'JOYSTICK', self.joy_msg
        elif keyboard_alive:
            source, msg = 'KEYBOARD', self.keyboard_msg
        else:
            source, msg = 'FAILSAFE', None
            self.reset_toggles()

        if source != self.source:
            self.get_logger().warn(f'SOURCE: {self.source} -> {source}')
            self.source = source

        if msg:
            self.process_buttons(msg)
            out = self.copy_motion(msg)
        else:
            out = ROVControl()  #all zeros -> neutral

        #Toggle states are the single source of truth for arm/mode/grip
        out.arm = self.arm_state
        out.alt_hold = self.alt_hold_state
        out.grip = self.grip_state

        self.pub.publish(out)

    #------------------------------------------------------------------
    #Button toggles (edge triggered)
    #------------------------------------------------------------------

    def process_buttons(self, msg: ROVControl):
        if msg.arm_button and not self.last_arm_button:
            self.arm_state = not self.arm_state
            self.get_logger().info(f'ARM = {self.arm_state}')

        if msg.alt_hold_button and not self.last_alt_button:
            self.alt_hold_state = not self.alt_hold_state
            self.get_logger().info(f'ALT_HOLD = {self.alt_hold_state}')

        if msg.grip_button and not self.last_grip_button:
            self.grip_state *= -1.0
            self.get_logger().info(f'GRIP = {self.grip_state}')

        self.last_arm_button = msg.arm_button
        self.last_alt_button = msg.alt_hold_button
        self.last_grip_button = msg.grip_button

    def reset_toggles(self):
        self.arm_state = False
        self.alt_hold_state = False
        self.grip_state = -1.0
        self.last_arm_button = False
        self.last_alt_button = False
        self.last_grip_button = False

    @staticmethod
    def copy_motion(src: ROVControl) -> ROVControl:
        out = ROVControl()
        out.surge = src.surge
        out.sway = src.sway
        out.heave = src.heave
        out.roll = src.roll
        out.pitch = src.pitch
        out.yaw = src.yaw
        return out


def main(args=None):
    rclpy.init(args=args)
    node = ROVFailsafeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
