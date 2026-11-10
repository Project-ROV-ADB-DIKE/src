"""sauvc_qual: SAUVC qualification mission (detection -> yaw command).

Trigger handling is the same as rov_videosubmission:
    one Empty on /rov/mission/trigger while idle  -> start the mission
    one Empty while the mission is running        -> abort (neutral + disarm)

On the real ROV the trigger comes from rolltrig_node. In simulation the ROV
cannot be tilted by hand, so publish the same message manually:
    ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty

Mission:
    IDLE -> ARM -> DIVE -> SETTLE_1 -> FORWARD_1 -> TRACK_1 -> PASS_1
         -> SETTLE_2 -> UTURN -> SETTLE_3 -> FORWARD_2 -> TRACK_2 -> PASS_2
         -> SETTLE_4 -> SURFACE -> DONE

Rules:
    - dive until depth > target_depth (basic if), then hold depth with ALT_HOLD
    - horizontal correction is yaw only, from error_x of the gate detection
    - no y-axis correction
    - every movement is followed by a still pause (SETTLE)
    - U-turn is open loop (yaw for a fixed time)
    - if the gate is never found, the mission surfaces instead of ramming
"""

import time
from enum import Enum

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from rov_msgs.msg import ROVCamera, ROVControl, ROVDepth


class State(Enum):
    IDLE = 'IDLE'
    ARM = 'ARM'
    DIVE = 'DIVE'
    SETTLE_1 = 'SETTLE_1'
    FORWARD_1 = 'FORWARD_1'
    TRACK_1 = 'TRACK_1'
    PASS_1 = 'PASS_1'
    SETTLE_2 = 'SETTLE_2'
    UTURN = 'UTURN'
    SETTLE_3 = 'SETTLE_3'
    FORWARD_2 = 'FORWARD_2'
    TRACK_2 = 'TRACK_2'
    PASS_2 = 'PASS_2'
    SETTLE_4 = 'SETTLE_4'
    SURFACE = 'SURFACE'
    DONE = 'DONE'
    ABORT = 'ABORT'


#States where no command is sent and the ROV stays disarmed
IDLE_STATES = (State.IDLE, State.DONE, State.ABORT)

#States that drive forward and correct the heading with yaw
TRACK_STATES = (State.FORWARD_1, State.TRACK_1, State.FORWARD_2, State.TRACK_2)


class SauvcQualNode(Node):

    def __init__(self):
        super().__init__('sauvc_qual')

        #-------------------------------------------------------------- params
        self.declare_parameter('camera_topic', '/sauvc/detection')
        self.declare_parameter('depth_topic', '/rov/sensor/depth')
        self.declare_parameter('trigger_topic', '/rov/mission/trigger')
        self.declare_parameter('command_topic', '/rov/control/command')
        self.declare_parameter('gate_class', 'gate')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('command_rate_hz', 20.0)

        self.declare_parameter('target_depth', 0.7)
        self.declare_parameter('surface_depth', 0.1)

        self.declare_parameter('arm_time_s', 1.0)
        self.declare_parameter('settle_s', 1.5)

        self.declare_parameter('dive_heave', -0.4)
        self.declare_parameter('surface_heave', 0.4)

        self.declare_parameter('surge', 0.4)
        self.declare_parameter('yaw_kp', 0.8)
        self.declare_parameter('yaw_limit', 0.5)

        self.declare_parameter('pass_bbox_h', 400.0)
        self.declare_parameter('pass_time_s', 3.0)

        self.declare_parameter('uturn_yaw', 0.5)
        self.declare_parameter('uturn_time_s', 3.0)

        self.declare_parameter('detection_timeout_s', 0.5)
        self.declare_parameter('search_timeout_s', 30.0)

        self.camera_topic = self.get_parameter('camera_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.trigger_topic = self.get_parameter('trigger_topic').value
        self.command_topic = self.get_parameter('command_topic').value
        self.gate_class = self.get_parameter('gate_class').value

        self.command_rate_hz = float(self.get_parameter('command_rate_hz').value)
        self.target_depth = float(self.get_parameter('target_depth').value)
        self.surface_depth = float(self.get_parameter('surface_depth').value)
        self.arm_time_s = float(self.get_parameter('arm_time_s').value)
        self.settle_s = float(self.get_parameter('settle_s').value)
        self.dive_heave = float(self.get_parameter('dive_heave').value)
        self.surface_heave = float(self.get_parameter('surface_heave').value)
        self.surge = float(self.get_parameter('surge').value)
        self.yaw_kp = float(self.get_parameter('yaw_kp').value)
        self.yaw_limit = float(self.get_parameter('yaw_limit').value)
        self.pass_bbox_h = float(self.get_parameter('pass_bbox_h').value)
        self.pass_time_s = float(self.get_parameter('pass_time_s').value)
        self.uturn_yaw = float(self.get_parameter('uturn_yaw').value)
        self.uturn_time_s = float(self.get_parameter('uturn_time_s').value)
        self.detection_timeout_s = float(
            self.get_parameter('detection_timeout_s').value
        )
        self.search_timeout_s = float(
            self.get_parameter('search_timeout_s').value
        )

        #------------------------------------------------------------ runtime
        self.depth = None
        self.gate = None
        self.last_detection_time = None
        self.search_start_time = None

        self.depth_warn_time = 0.0

        self.state = State.IDLE
        self.state_time = time.monotonic()

        #------------------------------------------------------------ ROS I/O
        self.control_pub = self.create_publisher(
            ROVControl, self.command_topic, 10
        )

        self.camera_sub = self.create_subscription(
            ROVCamera, self.camera_topic, self.camera_callback, 10
        )
        self.depth_sub = self.create_subscription(
            ROVDepth, self.depth_topic, self.depth_callback, 10
        )
        self.trigger_sub = self.create_subscription(
            Empty, self.trigger_topic, self.trigger_callback, 10
        )

        period = 1.0 / max(self.command_rate_hz, 1.0)
        self.timer = self.create_timer(period, self.control_loop)

        self.get_logger().info(
            f'sauvc_qual ready: state={self.state.value} '
            f'(trigger {self.trigger_topic} to start)'
        )

        if bool(self.get_parameter('auto_start').value):
            self.get_logger().warn('auto_start=true: starting without trigger')
            self.start_mission()

    #------------------------------------------------------------- callbacks
    def camera_callback(self, msg: ROVCamera):
        self.last_detection_time = time.monotonic()

        best = None
        for det in msg.detections:
            if det.class_id != self.gate_class:
                continue
            if best is None or det.score > best.score:
                best = det
        self.gate = best

    def depth_callback(self, msg: ROVDepth):
        self.depth = float(msg.depth)

    def trigger_callback(self, msg: Empty):
        if self.state in IDLE_STATES:
            self.start_mission()
        else:
            self.abort_mission()

    #--------------------------------------------------------------- mission
    def start_mission(self):
        self.search_start_time = None
        self.enter_state(State.ARM)
        self.get_logger().warn('MISSION START')

    def abort_mission(self):
        self.enter_state(State.ABORT)
        self.publish_idle()
        self.get_logger().warn('MISSION ABORT -> neutral + disarm + MANUAL')

    def finish_mission(self):
        self.enter_state(State.DONE)
        self.publish_idle()
        self.get_logger().warn('MISSION DONE -> neutral + disarm + MANUAL')

    def enter_state(self, state):
        if state == self.state:
            return
        self.state = state
        self.state_time = time.monotonic()

        if state in (State.FORWARD_1, State.FORWARD_2):
            self.search_start_time = self.state_time

        extra = ''
        if state == State.DIVE:
            extra = f' target={self.target_depth:.2f} m'
        elif state == State.SURFACE:
            extra = f' target={self.surface_depth:.2f} m'
        self.get_logger().info(f'STATE {state.value}{extra}')

    #----------------------------------------------------------- control loop
    def control_loop(self):
        now = time.monotonic()
        state = self.state

        if state in IDLE_STATES:
            self.publish_idle()
            return

        surge = 0.0
        heave = 0.0
        yaw = 0.0
        elapsed = now - self.state_time

        if state == State.ARM:
            if elapsed >= self.arm_time_s:
                self.enter_state(State.DIVE)

        elif state == State.DIVE:
            heave = self.dive_heave
            if self.depth is None:
                self._warn_waiting_depth(now)
            elif self.depth > self.target_depth:
                self.get_logger().info(
                    f'Depth {self.depth:.2f} m > {self.target_depth:.2f} m'
                )
                self.enter_state(State.SETTLE_1)

        elif state in (State.SETTLE_1, State.SETTLE_2, State.SETTLE_3,
                       State.SETTLE_4):
            if elapsed >= self.settle_s:
                self.enter_state(self._next_after_settle(state))

        elif state in TRACK_STATES:
            surge = self.surge
            gate = self._fresh_gate(now)

            if gate is not None:
                yaw = self._yaw_from_error(gate.error_x_norm)

                if gate.bbox_h >= self.pass_bbox_h:
                    #Close enough: no need for a separate TRACK phase
                    self._enter_pass(state)
                elif state in (State.FORWARD_1, State.FORWARD_2):
                    self.enter_state(self._track_state(state))
            else:
                self._warn_waiting_gate(now)

            if self._search_expired(now):
                self.get_logger().error(
                    f'Gate not passed within {self.search_timeout_s:.0f} s '
                    '(detection lost or gate never reached) -> surfacing'
                )
                self.enter_state(State.SURFACE)

        elif state == State.PASS_1:
            surge = self.surge
            if elapsed >= self.pass_time_s:
                self.enter_state(State.SETTLE_2)

        elif state == State.UTURN:
            yaw = self.uturn_yaw
            if elapsed >= self.uturn_time_s:
                self.enter_state(State.SETTLE_3)

        elif state == State.PASS_2:
            surge = self.surge
            if elapsed >= self.pass_time_s:
                self.enter_state(State.SETTLE_4)

        elif state == State.SURFACE:
            heave = self.surface_heave
            if self.depth is None:
                self._warn_waiting_depth(now)
            elif self.depth <= self.surface_depth:
                self.get_logger().info(f'Surfaced (depth {self.depth:.2f} m)')
                self.finish_mission()
                return

        self.publish_command(surge=surge, heave=heave, yaw=yaw)

    #-------------------------------------------------------------- helpers
    def _track_state(self, forward_state):
        return State.TRACK_1 if forward_state == State.FORWARD_1 else State.TRACK_2

    def _enter_pass(self, state):
        if state in (State.FORWARD_1, State.TRACK_1):
            self.enter_state(State.PASS_1)
        else:
            self.enter_state(State.PASS_2)

    def _next_after_settle(self, settle_state):
        return {
            State.SETTLE_1: State.FORWARD_1,
            State.SETTLE_2: State.UTURN,
            State.SETTLE_3: State.FORWARD_2,
            State.SETTLE_4: State.SURFACE,
        }[settle_state]

    def _yaw_from_error(self, error_x_norm):
        yaw = self.yaw_kp * float(error_x_norm)
        return max(-self.yaw_limit, min(self.yaw_limit, yaw))

    def _fresh_gate(self, now):
        if self.gate is None or self.last_detection_time is None:
            return None
        if (now - self.last_detection_time) > self.detection_timeout_s:
            return None
        return self.gate

    def _search_expired(self, now):
        return (self.search_start_time is not None
                and (now - self.search_start_time) > self.search_timeout_s)

    def _warn_waiting_depth(self, now):
        if now - self.depth_warn_time >= 5.0:
            self.depth_warn_time = now
            self.get_logger().warn('Waiting for depth on ' + self.depth_topic)

    def _warn_waiting_gate(self, now):
        if now - self.depth_warn_time >= 5.0:
            self.depth_warn_time = now
            self.get_logger().warn('No gate detected, going straight')

    #------------------------------------------------------------ publishing
    def publish_idle(self):
        self._publish(arm=False, alt_hold=False)

    def publish_command(self, surge, heave, yaw):
        self._publish(
            arm=True, alt_hold=True, surge=surge, heave=heave, yaw=yaw
        )

    def _publish(self, arm, alt_hold, surge=0.0, heave=0.0, yaw=0.0):
        msg = ROVControl()
        msg.arm = bool(arm)
        msg.alt_hold = bool(alt_hold)
        msg.surge = float(surge)
        msg.heave = float(heave)
        msg.yaw = float(yaw)
        self.control_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SauvcQualNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_idle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
