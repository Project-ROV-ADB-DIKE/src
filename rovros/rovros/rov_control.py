"""Control node: /rov/control/command -> Pixhawk RC override.

Data flow:
    joystick/keyboard -> failsafe node -> /rov/control/command -> this node -> mavlink-router:14551

Safety features:
    - command watchdog: no command for COMMAND_TIMEOUT -> neutral + disarm
    - heartbeat watchdog: no Pixhawk heartbeat for HEARTBEAT_TIMEOUT -> log + disarm
    - safe shutdown: neutral + disarm on node exit
"""

import time

import rclpy
from rclpy.node import Node

from rov_msgs.msg import ROVControl

from pymavlink import mavutil

#Batas: PWM gerak maks 85% -> 1160 s/d 1840
PWM_MIN = 1160
PWM_MAX = 1840


class ROVControlNode(Node):

    def __init__(self):
        super().__init__('rov_control_node')

        #Pixhawk via mavlink-router (see scripts/start_mavlink_router.sh)
        self.master = mavutil.mavlink_connection('127.0.0.1:14551', baud=57600)

        self.get_logger().info('Waiting for Pixhawk heartbeat...')
        heartbeat = self.master.wait_heartbeat()
        self.target_system = heartbeat.get_srcSystem()
        self.target_component = heartbeat.get_srcComponent()
        self.get_logger().info(
            f'Pixhawk connected (system={self.target_system}, component={self.target_component})'
        )

        #Latest command from failsafe node
        self.cmd = None
        self.last_command_time = None

        #Pixhawk state read from heartbeat
        self.armed = False
        self.current_mode = 'UNKNOWN'
        self.update_pixhawk_state(heartbeat)

        #Track what we already sent, so each arm/mode change is sent only once
        self.sent_arm = False
        self.sent_alt_hold = False

        #Watchdogs (seconds)
        self.COMMAND_TIMEOUT = 0.5
        self.HEARTBEAT_TIMEOUT = 3.0
        self.last_heartbeat_time = time.monotonic()
        self.link_lost = False

        #Throttle DISARM/MANUAL repetition while in failsafe (seconds)
        self.failsafe_interval = 0.2
        self.last_failsafe_command = 0.0

        self.command_sub = self.create_subscription(
            ROVControl, '/rov/control/command', self.command_callback, 10
        )

        self.control_timer = self.create_timer(0.01, self.control_loop)      #100 Hz
        self.heartbeat_timer = self.create_timer(0.1, self.read_heartbeat)   #10 Hz
        self.status_timer = self.create_timer(1.0, self.log_status)          #1 Hz

        self.get_logger().warn(
            'No command yet -> FAILSAFE active. ROV stays disarmed until input arrives.'
        )

    #------------------------------------------------------------------
    #Input
    #------------------------------------------------------------------

    def command_callback(self, msg: ROVControl):
        self.cmd = msg
        self.last_command_time = time.monotonic()

    #------------------------------------------------------------------
    #Pixhawk heartbeat
    #------------------------------------------------------------------

    def read_heartbeat(self):
        #Drain all pending heartbeats so the buffer does not back up
        while True:
            heartbeat = self.master.recv_match(type='HEARTBEAT', blocking=False)
            if heartbeat is None:
                break
            self.update_pixhawk_state(heartbeat)
            self.last_heartbeat_time = time.monotonic()

        if time.monotonic() - self.last_heartbeat_time > self.HEARTBEAT_TIMEOUT:
            if not self.link_lost:
                self.link_lost = True
                self.get_logger().error('Pixhawk heartbeat LOST -> link down')

    def update_pixhawk_state(self, heartbeat):
        self.armed = bool(
            heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )
        mode = mavutil.mode_string_v10(heartbeat)
        self.current_mode = mode if mode else 'UNKNOWN'

    #------------------------------------------------------------------
    #Main loop: 100 Hz
    #------------------------------------------------------------------

    def control_loop(self):
        #No command ever received
        if self.last_command_time is None:
            self.enforce_failsafe()
            return

        #Command watchdog: failsafe node died or input stopped
        if time.monotonic() - self.last_command_time > self.COMMAND_TIMEOUT:
            self.enforce_failsafe()
            return

        msg = self.cmd

        #Arm / disarm on state change
        if msg.arm != self.sent_arm:
            self.arm_disarm(msg.arm)
            self.sent_arm = msg.arm

        #Alt hold / manual on state change
        if msg.alt_hold != self.sent_alt_hold:
            self.set_mode('ALT_HOLD' if msg.alt_hold else 'MANUAL')
            self.sent_alt_hold = msg.alt_hold

        #RC override, one channel per DOF
        self.send_rc_override(
            roll=self.to_pwm(msg.roll),
            pitch=self.to_pwm(msg.pitch),
            heave=self.to_pwm(msg.heave),
            yaw=self.to_pwm(msg.yaw),
            surge=self.to_pwm(msg.surge),
            sway=self.to_pwm(msg.sway),
            grip=self.grip_pwm(msg.grip),
        )

    #------------------------------------------------------------------
    #Failsafe: neutral PWM + disarm + manual
    #------------------------------------------------------------------

    def enforce_failsafe(self):
        self.send_neutral()

        #Do not spam DISARM/MANUAL every cycle
        if time.monotonic() - self.last_failsafe_command < self.failsafe_interval:
            return
        self.last_failsafe_command = time.monotonic()

        if self.sent_arm:
            self.arm_disarm(False)
            self.sent_arm = False
        if self.sent_alt_hold:
            self.set_mode('MANUAL')
            self.sent_alt_hold = False

    #------------------------------------------------------------------
    #MAVLink helpers
    #------------------------------------------------------------------

    def send_rc_override(self, **channels):
        """Send PWM for channels 1-7. Unused channels = 65535 (ignored)."""
        override = [65535] * 18
        for i, (name, pwm) in enumerate(channels.items()):
            override[i] = pwm

        self.master.mav.rc_channels_override_send(
            self.target_system, self.target_component, *override
        )

    def send_neutral(self):
        self.send_rc_override(**{name: 1500 for name in self.CHANNELS})

    CHANNELS = ['roll', 'pitch', 'heave', 'yaw', 'surge', 'sway', 'grip']

    def arm_disarm(self, arm: bool):
        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1.0 if arm else 0.0,
            0, 0, 0, 0, 0, 0,
        )
        self.get_logger().warn(f'{"ARM" if arm else "DISARM"} command sent')

    def set_mode(self, mode_name: str):
        modes = self.master.mode_mapping()
        if not modes or mode_name not in modes:
            self.get_logger().error(f'Mode {mode_name} not available on Pixhawk')
            return

        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            modes[mode_name],
            0, 0, 0, 0, 0,
        )
        self.get_logger().info(f'Set mode: {mode_name}')

    #------------------------------------------------------------------
    #Conversion helpers
    #------------------------------------------------------------------

    @staticmethod
    def to_pwm(value) -> int:
        """-1.0 -> 1160, 0.0 -> 1500, +1.0 -> 1840 (limit 85%, atas dosen)."""
        value = max(-1.0, min(1.0, float(value)))
        span = (PWM_MAX - PWM_MIN) / 2.0      #340
        return int(round(1500 + span * value))

    @staticmethod
    def grip_pwm(value) -> int:
        """-1.0 -> 1000 (open), +1.0 -> 2000 (close)."""
        value = max(-1.0, min(1.0, float(value)))
        return int(round(1500 + 500 * value))

    #------------------------------------------------------------------
    #Status
    #------------------------------------------------------------------

    def log_status(self):
        failsafe = self.last_command_time is None or (
            time.monotonic() - self.last_command_time > self.COMMAND_TIMEOUT
        )
        self.get_logger().info(
            f'[ROV] MODE={self.current_mode} | '
            f'ARM={"ARMED" if self.armed else "DISARMED"} | '
            f'FAILSAFE={"ACTIVE" if failsafe else "off"} | '
            f'LINK={"LOST" if self.link_lost else "ok"}'
        )

    #------------------------------------------------------------------
    #Shutdown
    #------------------------------------------------------------------

    def destroy_node(self):
        self.get_logger().warn('Shutdown -> neutral + disarm')
        try:
            self.send_neutral()
            self.arm_disarm(False)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ROVControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
